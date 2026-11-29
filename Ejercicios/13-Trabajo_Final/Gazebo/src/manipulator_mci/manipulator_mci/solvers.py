"""Solvers de MCI reutilizables sobre la cadena leída desde el URDF."""

from __future__ import annotations

from dataclasses import dataclass
from math import acos, asin, atan2, cos, pi, sin, sqrt
from typing import Mapping

import numpy as np

from manipulator_core.jacobian import geometric_jacobian
from manipulator_core.urdf_graph import KinematicGraph, joint_motion
from manipulator_mcd.dh import direct_urdf_fk


@dataclass(frozen=True)
class IKResult:
    joint_names: tuple[str, ...]
    positions: np.ndarray
    status: str
    iterations: int
    position_error: float
    orientation_error: float
    message: str


def pose_from_xyz_rpy(values: list[float] | tuple[float, ...]) -> np.ndarray:
    """Matriz homogénea con R = Rz(yaw) Ry(pitch) Rx(roll)."""
    if len(values) != 6:
        raise ValueError("La pose debe contener x, y, z, roll, pitch, yaw")
    x, y, z, roll, pitch, yaw = map(float, values)
    cr, sr = cos(roll), sin(roll)
    cp, sp = cos(pitch), sin(pitch)
    cy, sy = cos(yaw), sin(yaw)
    result = np.eye(4)
    result[:3, :3] = np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])
    result[:3, 3] = [x, y, z]
    return result


def _rotation_vector(rotation: np.ndarray) -> np.ndarray:
    """Logaritmo de SO(3), como vector eje-ángulo, estable cerca de cero."""
    cosine = float(np.clip((np.trace(rotation) - 1.0) * 0.5, -1.0, 1.0))
    angle = float(np.arccos(cosine))
    skew = 0.5 * np.array([
        rotation[2, 1] - rotation[1, 2],
        rotation[0, 2] - rotation[2, 0],
        rotation[1, 0] - rotation[0, 1],
    ])
    if angle < 1e-8:
        return skew
    if pi - angle < 1e-6:
        # Cerca de pi, la parte antisimétrica pierde precisión. Extraer el
        # eje de la diagonal evita dividir por un seno casi nulo.
        axis = np.sqrt(np.maximum((np.diag(rotation) + 1.0) * 0.5, 0.0))
        largest = int(np.argmax(axis))
        if axis[largest] < 1e-8:
            return np.zeros(3)
        if largest == 0:
            axis[1] = np.copysign(axis[1], rotation[0, 1] + rotation[1, 0])
            axis[2] = np.copysign(axis[2], rotation[0, 2] + rotation[2, 0])
        elif largest == 1:
            axis[0] = np.copysign(axis[0], rotation[0, 1] + rotation[1, 0])
            axis[2] = np.copysign(axis[2], rotation[1, 2] + rotation[2, 1])
        else:
            axis[0] = np.copysign(axis[0], rotation[0, 2] + rotation[2, 0])
            axis[1] = np.copysign(axis[1], rotation[1, 2] + rotation[2, 1])
        return angle * axis / np.linalg.norm(axis)
    return (angle / sin(angle)) * skew


def pose_error(target: np.ndarray, current: np.ndarray) -> tuple[np.ndarray, float, float]:
    position = target[:3, 3] - current[:3, 3]
    orientation = _rotation_vector(target[:3, :3] @ current[:3, :3].T)
    error = np.r_[position, orientation]
    return error, float(np.linalg.norm(position)), float(np.linalg.norm(orientation))


def _joint_axes(graph: KinematicGraph, positions: Mapping[str, float]):
    """Devuelve, en la base, el origen y dirección de cada eje móvil actual."""
    transform = np.eye(4)
    geometry: dict[str, tuple[np.ndarray, np.ndarray]] = {}
    for joint in graph.fixed_and_movable_chain:
        transform = transform @ joint.origin
        if joint.kind == "fixed":
            continue
        origin = transform[:3, 3].copy()
        axis = transform[:3, :3] @ joint.axis
        geometry[joint.name] = (origin, axis / np.linalg.norm(axis))
        transform = transform @ joint_motion(joint, float(positions[joint.name]))
    return geometry


def _least_squares_axis_intersection(axes: list[tuple[np.ndarray, np.ndarray]]) -> tuple[np.ndarray, float]:
    """Punto que minimiza la distancia cuadrática a las rectas de eje dadas."""
    matrix = np.zeros((3, 3))
    right = np.zeros(3)
    for origin, direction in axes:
        projector = np.eye(3) - np.outer(direction, direction)
        matrix += projector
        right += projector @ origin
    if np.linalg.matrix_rank(matrix, tol=1e-10) < 3:
        raise ValueError("Los ejes de muñeca no determinan un centro único")
    center = np.linalg.solve(matrix, right)
    residual = max(float(np.linalg.norm(np.cross(center - origin, direction)))
                   for origin, direction in axes)
    return center, residual


def solve_spherical_wrist_decoupled(
    graph: KinematicGraph,
    target: np.ndarray,
    seed: Mapping[str, float],
    *,
    damping: float = 0.05,
    position_tolerance: float = 1e-4,
    orientation_tolerance: float = 1e-3,
    concurrency_tolerance: float = 1e-5,
    max_iterations: int = 250,
    max_step: float = 0.25,
) -> IKResult:
    """Desacopla posición del centro y orientación de las últimas tres juntas.

    Para la cadena redundante de siete ejes, las cuatro juntas de brazo posicionan
    el centro mediante el paso de mínimo cambio DLS; la semilla selecciona la
    rama de redundancia. Las últimas tres resuelven la orientación. Es un solver
    geométrico iterativo, no una fórmula cerrada universal.
    """
    names = graph.joint_names
    if len(names) != 7:
        raise ValueError("Este desacoplo didáctico requiere una cadena de siete juntas")
    if set(names) - seed.keys():
        raise KeyError(f"Faltan valores semilla para {sorted(set(names) - seed.keys())}")
    q = np.array([float(seed[name]) for name in names])
    specs = {vertex.joint.name: vertex.joint for vertex in graph.vertices}
    lower = np.array([specs[name].lower if specs[name].lower is not None else -np.inf for name in names])
    upper = np.array([specs[name].upper if specs[name].upper is not None else np.inf for name in names])

    seed_state = dict(zip(names, q))
    seed_axes = _joint_axes(graph, seed_state)
    center, concurrency_error = _least_squares_axis_intersection(
        [seed_axes[name] for name in names[-3:]]
    )
    if concurrency_error > concurrency_tolerance:
        raise ValueError(
            f"Las tres últimas juntas no concurren: error de intersección {concurrency_error:.3e} m"
        )
    seed_pose = direct_urdf_fk(graph, seed_state)
    wrist_offset_in_tool = seed_pose[:3, :3].T @ (seed_pose[:3, 3] - center)
    target_center = target[:3, 3] - target[:3, :3] @ wrist_offset_in_tool

    arm_names = names[:4]
    for iteration in range(max_iterations):
        state = dict(zip(names, q))
        axes = _joint_axes(graph, state)
        center_now, concurrency_error = _least_squares_axis_intersection(
            [axes[name] for name in names[-3:]]
        )
        if concurrency_error > concurrency_tolerance:
            raise ValueError("El centro de muñeca dejó de ser común al variar el brazo")
        position_error = target_center - center_now
        if np.linalg.norm(position_error) <= position_tolerance:
            break
        jacobian = np.column_stack([
            np.cross(axes[name][1], center_now - axes[name][0]) for name in arm_names
        ])
        delta = np.linalg.solve(jacobian.T @ jacobian + damping**2 * np.eye(len(arm_names)),
                                jacobian.T @ position_error)
        largest = float(np.max(np.abs(delta)))
        if largest > max_step:
            delta *= max_step / largest
        old_norm = float(np.linalg.norm(position_error))
        accepted = False
        scale = 1.0
        for _ in range(12):
            candidate = q.copy()
            candidate[:4] = np.clip(q[:4] + scale * delta, lower[:4], upper[:4])
            candidate_state = dict(zip(names, candidate))
            candidate_axes = _joint_axes(graph, candidate_state)
            candidate_center, _ = _least_squares_axis_intersection(
                [candidate_axes[name] for name in names[-3:]]
            )
            if np.linalg.norm(target_center - candidate_center) < old_norm - 1e-12:
                q = candidate
                accepted = True
                break
            scale *= 0.5
        if not accepted:
            raise RuntimeError("El subproblema de posición se ha estancado")
    else:
        raise RuntimeError("El subproblema de posición alcanzó el máximo de iteraciones")

    # La semilla guía el movimiento de las cuatro juntas de brazo; la etapa de
    # orientación actualiza solo los tres joints de muñeca.
    for wrist_iteration in range(max_iterations):
        state = dict(zip(names, q))
        current_pose = direct_urdf_fk(graph, state)
        orientation_error = _rotation_vector(target[:3, :3] @ current_pose[:3, :3].T)
        if np.linalg.norm(orientation_error) <= orientation_tolerance:
            break
        axes = _joint_axes(graph, state)
        wrist_jacobian = np.column_stack([axes[name][1] for name in names[-3:]])
        delta = np.linalg.solve(wrist_jacobian.T @ wrist_jacobian + damping**2 * np.eye(3),
                                wrist_jacobian.T @ orientation_error)
        largest = float(np.max(np.abs(delta)))
        if largest > max_step:
            delta *= max_step / largest
        old_norm = float(np.linalg.norm(orientation_error))
        accepted = False
        scale = 1.0
        for _ in range(12):
            candidate = q.copy()
            candidate[-3:] = np.clip(q[-3:] + scale * delta, lower[-3:], upper[-3:])
            candidate_pose = direct_urdf_fk(graph, dict(zip(names, candidate)))
            candidate_error = _rotation_vector(target[:3, :3] @ candidate_pose[:3, :3].T)
            if np.linalg.norm(candidate_error) < old_norm - 1e-12:
                q = candidate
                accepted = True
                break
            scale *= 0.5
        if not accepted:
            raise RuntimeError("El subproblema de orientación se ha estancado")
    else:
        raise RuntimeError("El subproblema de orientación alcanzó el máximo de iteraciones")

    final_pose = direct_urdf_fk(graph, dict(zip(names, q)))
    _, position_error, orientation_error = pose_error(target, final_pose)
    status = ("converged" if position_error <= position_tolerance and
              orientation_error <= orientation_tolerance else "pose_incompatible")
    return IKResult(names, q.copy(), status, iteration + wrist_iteration + 2,
                    position_error, orientation_error,
                    "Desacoplo resuelto y verificado con el MCD." if status == "converged" else
                    "Las subsoluciones no reprodujeron la pose dentro de tolerancia.")


def solve_iterative(
    graph: KinematicGraph,
    target: np.ndarray,
    seed: Mapping[str, float],
    *,
    method: str = "dls",
    max_iterations: int = 250,
    position_tolerance: float = 1e-4,
    orientation_tolerance: float = 1e-3,
    damping: float = 0.05,
    orientation_scale: float = 0.25,
    max_step: float = 0.25,
) -> IKResult:
    """Newton local con pseudoinversa SVD o mínimos cuadrados amortiguados."""
    method = method.lower()
    if method not in {"pinv", "dls"}:
        raise ValueError("method debe ser 'pinv' o 'dls'")
    if max_iterations < 1 or damping < 0 or orientation_scale <= 0 or max_step <= 0:
        raise ValueError("Iteraciones, amortiguamiento, escala y paso deben ser válidos")
    names = graph.joint_names
    if set(names) - seed.keys():
        raise KeyError(f"Faltan valores semilla para {sorted(set(names) - seed.keys())}")
    q = np.array([float(seed[name]) for name in names])
    specs = {vertex.joint.name: vertex.joint for vertex in graph.vertices}
    lower = np.array([specs[name].lower if specs[name].lower is not None else -np.inf for name in names])
    upper = np.array([specs[name].upper if specs[name].upper is not None else np.inf for name in names])
    weights = np.diag([1.0, 1.0, 1.0, orientation_scale, orientation_scale, orientation_scale])
    best_error = np.inf
    position_norm = orientation_norm = np.inf

    for iteration in range(max_iterations + 1):
        state = dict(zip(names, q))
        current = direct_urdf_fk(graph, state)
        error, position_norm, orientation_norm = pose_error(target, current)
        if position_norm <= position_tolerance and orientation_norm <= orientation_tolerance:
            return IKResult(names, q.copy(), "converged", iteration, position_norm, orientation_norm,
                            "La pose cumple ambas tolerancias.")
        if iteration == max_iterations:
            break
        jacobian = geometric_jacobian(graph, state).matrix
        weighted_j = weights @ jacobian
        weighted_e = weights @ error
        if method == "pinv":
            delta = np.linalg.pinv(weighted_j, rcond=1e-6) @ weighted_e
        else:
            delta = np.linalg.solve(
                weighted_j.T @ weighted_j + damping**2 * np.eye(len(names)),
                weighted_j.T @ weighted_e,
            )
        largest = float(np.max(np.abs(delta)))
        if largest > max_step:
            delta *= max_step / largest

        # Búsqueda de paso: aceptar una actualización solo si reduce el residuo
        # ponderado. El estado se vuelve a evaluar con el MCD exacto en cada intento.
        current_cost = float(np.linalg.norm(weighted_e))
        accepted = False
        scale = 1.0
        for _ in range(12):
            candidate = np.clip(q + scale * delta, lower, upper)
            candidate_state = dict(zip(names, candidate))
            candidate_pose = direct_urdf_fk(graph, candidate_state)
            candidate_error, _, _ = pose_error(target, candidate_pose)
            candidate_cost = float(np.linalg.norm(weights @ candidate_error))
            if candidate_cost < current_cost - 1e-12:
                q = candidate
                best_error = candidate_cost
                accepted = True
                break
            scale *= 0.5
        if not accepted:
            message = "El paso local no reduce el residuo; posible semilla desfavorable, límite o singularidad."
            return IKResult(names, q.copy(), "stalled", iteration, position_norm, orientation_norm, message)

    return IKResult(names, q.copy(), "max_iterations", max_iterations, position_norm, orientation_norm,
                    f"No se alcanzaron ambas tolerancias; residuo ponderado={best_error:.6g}.")


def solve_ur5e_analytic(
    graph: KinematicGraph,
    target: np.ndarray,
    seed: Mapping[str, float],
    *,
    position_tolerance: float = 1e-5,
    orientation_tolerance: float = 1e-5,
    zero_tolerance: float = 1e-8,
) -> list[IKResult]:
    """Genera ramas analíticas para el UR5e de la cadena de referencia local.

    La reducción sigue la solución cerrada UR usada por ros-industrial para
    esta familia y sus parámetros UR5e nominales. El marco analítico difiere
    del marco ``tool0`` local solo en una rotación fija; todas las candidatas
    se validan con la FK URDF para detectar cualquier incompatibilidad.
    """
    if len(graph.joint_names) != 6:
        raise ValueError("El solver cerrado UR5e requiere seis juntas revolutas")
    if set(graph.joint_names) - seed.keys():
        raise KeyError(f"Faltan valores semilla para {sorted(set(graph.joint_names) - seed.keys())}")
    d1, a2, a3, d4, d5, d6 = 0.1625, -0.4250, -0.3922, 0.1333, 0.0997, 0.0996
    # Rotación constante entre el efector analítico UR (mismo origen) y tool0
    # del URDF de esta wiki. Se deriva comparando ambas FK en la postura cero.
    analytic_to_tool = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
    analytic_target = target.copy()
    analytic_target[:3, :3] = target[:3, :3] @ analytic_to_tool.T
    r = analytic_target[:3, :3]
    p = analytic_target[:3, 3]
    # Cambio de signos/índices exacto del array fila-principal a las variables
    # del despeje analítico publicado por ROS-Industrial.
    T02, T00, T01, T03 = -r[0, 0], r[0, 1], r[0, 2], -p[0]
    T12, T10, T11, T13 = -r[1, 0], r[1, 1], r[1, 2], -p[1]
    T22, T20, T21, T23 = r[2, 0], -r[2, 1], -r[2, 2], p[2]
    A, B = d6*T12 - T13, d6*T02 - T03
    radius2 = A*A + B*B
    q1_values: list[float] = []
    if abs(A) < zero_tolerance:
        if abs(B) < zero_tolerance:
            return [IKResult(graph.joint_names, np.full(6, np.nan), "singular", 0, np.inf, np.inf,
                             "La geometría no determina q1 en esta postura singular.")]
        ratio = -d4 / B
        if abs(ratio) > 1.0 + zero_tolerance:
            return [IKResult(graph.joint_names, np.full(6, np.nan), "unreachable", 0, np.inf, np.inf,
                             "No existe solución real para q1.")]
        first = asin(float(np.clip(ratio, -1.0, 1.0)))
        q1_values = [first % (2*pi), (pi-first) % (2*pi)]
    elif abs(B) < zero_tolerance:
        ratio = d4 / A
        if abs(ratio) > 1.0 + zero_tolerance:
            return [IKResult(graph.joint_names, np.full(6, np.nan), "unreachable", 0, np.inf, np.inf,
                             "No existe solución real para q1.")]
        first = acos(float(np.clip(ratio, -1.0, 1.0)))
        q1_values = [first, (2*pi-first) % (2*pi)]
    elif d4*d4 > radius2 + zero_tolerance:
        return [IKResult(graph.joint_names, np.full(6, np.nan), "unreachable", 0, np.inf, np.inf,
                         "El objetivo no satisface la ecuación geométrica del hombro.")]
    else:
        offset = acos(float(np.clip(d4 / sqrt(radius2), -1.0, 1.0)))
        direction = atan2(-B, A)
        q1_values = [(direction + offset) % (2*pi), (direction-offset) % (2*pi)]

    specs = {vertex.joint.name: vertex.joint for vertex in graph.vertices}
    seed_vector = np.array([float(seed[name]) for name in graph.joint_names])
    raw_solutions: list[np.ndarray] = []
    for q1 in q1_values:
        s1, c1 = sin(q1), cos(q1)
        numerator = T03*s1 - T13*c1 - d4
        ratio5 = numerator / d6
        if abs(ratio5) > 1.0 + zero_tolerance:
            continue
        angle5 = acos(float(np.clip(ratio5, -1.0, 1.0)))
        for q5 in (angle5, (2*pi-angle5) % (2*pi)):
            c5, s5 = cos(q5), sin(q5)
            if abs(s5) < zero_tolerance:
                q6 = seed_vector[5] % (2*pi)
            else:
                sign_s5 = -1.0 if s5 < 0.0 else 1.0
                q6 = atan2(sign_s5 * -(T01*s1 - T11*c1),
                           sign_s5 * (T00*s1 - T10*c1)) % (2*pi)
            c6, s6 = cos(q6), sin(q6)
            x04x = -s5*(T02*c1 + T12*s1) - c5*(s6*(T01*c1 + T11*s1) - c6*(T00*c1 + T10*s1))
            x04y = c5*(T20*c6 - T21*s6) - T22*s5
            p13x = d5*(s6*(T00*c1 + T10*s1) + c6*(T01*c1 + T11*s1)) - d6*(T02*c1 + T12*s1) + T03*c1 + T13*s1
            p13y = T23 - d1 - d6*T22 + d5*(T21*c6 + T20*s6)
            c3 = (p13x*p13x + p13y*p13y - a2*a2 - a3*a3) / (2*a2*a3)
            if abs(abs(c3)-1.0) < zero_tolerance:
                c3 = float(np.sign(c3))
            elif abs(c3) > 1.0:
                continue
            angle3 = acos(float(np.clip(c3, -1.0, 1.0)))
            denominator = a2*a2 + a3*a3 + 2*a2*a3*c3
            if denominator < zero_tolerance:
                continue
            aa, bb = a2 + a3*c3, a3*sin(angle3)
            q2_values = [
                atan2((aa*p13y-bb*p13x)/denominator, (aa*p13x+bb*p13y)/denominator),
                atan2((aa*p13y+bb*p13x)/denominator, (aa*p13x-bb*p13y)/denominator),
            ]
            q3_values = [angle3, (2*pi-angle3) % (2*pi)]
            for branch in range(2):
                q2, q3 = q2_values[branch], q3_values[branch]
                c23, s23 = cos(q2+q3), sin(q2+q3)
                q4 = atan2(c23*x04y-s23*x04x, x04x*c23+x04y*s23)
                raw_solutions.append(np.array([q1, q2 % (2*pi), q3, q4 % (2*pi), q5, q6]))

    results: list[IKResult] = []
    for raw in raw_solutions:
        adjusted = raw.copy()
        admissible = True
        for index, name in enumerate(graph.joint_names):
            joint = specs[name]
            options = [raw[index] + 2*pi*k for k in range(-2, 3)]
            if joint.lower is not None:
                options = [value for value in options if value >= joint.lower-1e-9]
            if joint.upper is not None:
                options = [value for value in options if value <= joint.upper+1e-9]
            if not options:
                admissible = False
                break
            adjusted[index] = min(options, key=lambda value: abs(value-seed_vector[index]))
        if not admissible:
            continue
        if any(np.linalg.norm((adjusted-prior+pi) % (2*pi)-pi) < 1e-6 for prior in
               [item.positions for item in results if item.status == "converged"]):
            continue
        pose = direct_urdf_fk(graph, dict(zip(graph.joint_names, adjusted)))
        _, pe, oe = pose_error(target, pose)
        status = "converged" if pe <= position_tolerance and oe <= orientation_tolerance else "verification_failed"
        results.append(IKResult(graph.joint_names, adjusted, status, 0, pe, oe,
                                "Candidata cerrada validada con FK URDF." if status == "converged" else
                                "La candidata no coincide con el MCD local; revisar marcos/offsets."))
    if not results:
        return [IKResult(graph.joint_names, np.full(6, np.nan), "unreachable", 0, np.inf, np.inf,
                         "No se generaron candidatas reales dentro de los límites articulares.")]
    return results


def solve_scara_geometric(
    target: np.ndarray,
    *,
    link_1: float = 0.25,
    link_2: float = 0.25,
    z_at_zero: float = 0.0,
    yaw_offset: float = 0.0,
    position_tolerance: float = 1e-6,
    orientation_tolerance: float = 1e-6,
) -> list[IKResult]:
    """Solución geométrica de las dos R y la P del SCARA local.

    Devuelve ambas ramas si son reales y reproduce la orientación completa
    únicamente cuando esta es compatible con la cadena RRP.
    """
    if link_1 <= 0 or link_2 <= 0:
        raise ValueError("Las longitudes de los eslabones deben ser positivas")
    x, y, z = target[:3, 3]
    c2 = (x*x + y*y - link_1*link_1 - link_2*link_2) / (2.0*link_1*link_2)
    if c2 < -1.0 - 1e-10 or c2 > 1.0 + 1e-10:
        return [IKResult(("joint1", "joint2", "joint3"), np.full(3, np.nan), "unreachable", 0,
                         float("inf"), float("inf"), "La posición XY queda fuera del alcance planar.")]
    c2 = float(np.clip(c2, -1.0, 1.0))
    solutions: list[IKResult] = []
    for q2 in (float(np.arccos(c2)), -float(np.arccos(c2))):
        q1 = atan2(y, x) - atan2(link_2*sin(q2), link_1 + link_2*cos(q2))
        q3 = z_at_zero - float(z)
        predicted_yaw = q1 + q2 + yaw_offset
        predicted = np.eye(4)
        predicted[:3, :3] = np.array([
            [cos(predicted_yaw), -sin(predicted_yaw), 0.0],
            [sin(predicted_yaw), cos(predicted_yaw), 0.0],
            [0.0, 0.0, 1.0],
        ])
        predicted[:3, 3] = [link_1*cos(q1) + link_2*cos(q1+q2),
                            link_1*sin(q1) + link_2*sin(q1+q2), z_at_zero-q3]
        error, position_error, orientation_error = pose_error(target, predicted)
        compatible = position_error <= position_tolerance and orientation_error <= orientation_tolerance
        solutions.append(IKResult(
            ("joint1", "joint2", "joint3"), np.array([q1, q2, q3]),
            "converged" if compatible else "pose_incompatible", 0,
            position_error, orientation_error,
            "Rama geométrica válida y pose completa compatible." if compatible else
            "La posición es válida, pero la orientación pedida no pertenece al espacio de poses SCARA.",
        ))
    # En los límites, q2=+0 y q2=-0 describen la misma postura.
    if len(solutions) == 2 and np.linalg.norm(solutions[0].positions-solutions[1].positions) < 1e-9:
        return solutions[:1]
    return solutions
