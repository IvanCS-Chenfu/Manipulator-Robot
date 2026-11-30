"""MCI numérico DLS usando exclusivamente la cadena cinemática extraída del URDF."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Mapping

import numpy as np

from .jacobian import geometric_jacobian
from .urdf_graph import KinematicGraph, forward_kinematics


@dataclass(frozen=True)
class IKResult:
    joint_names: tuple[str, ...]
    positions: np.ndarray
    status: str
    iterations: int
    position_error: float
    orientation_error: float
    message: str


def rotation_log(rotation: np.ndarray) -> np.ndarray:
    """Vector eje-ángulo principal de una rotación SO(3)."""
    cosine = float(np.clip((np.trace(rotation) - 1.0) * 0.5, -1.0, 1.0))
    angle = float(np.arccos(cosine))
    skew = 0.5 * np.array(
        [rotation[2, 1] - rotation[1, 2], rotation[0, 2] - rotation[2, 0],
         rotation[1, 0] - rotation[0, 1]], dtype=float
    )
    if angle < 1e-8:
        return skew
    sine = float(np.sin(angle))
    if abs(sine) > 1e-7:
        return skew * (angle / sine)
    # Cerca de pi, la fórmula por seno está mal condicionada.
    values, vectors = np.linalg.eigh((rotation + np.eye(3)) * 0.5)
    axis = vectors[:, int(np.argmax(values))]
    pivot = int(np.argmax(np.abs(axis)))
    if axis[pivot] < 0.0:
        axis = -axis
    return angle * axis


def pose_error(target: np.ndarray, actual: np.ndarray) -> tuple[np.ndarray, float, float]:
    """Error [posición; rotación] expresado en la base del robot."""
    position = target[:3, 3] - actual[:3, 3]
    orientation = rotation_log(target[:3, :3] @ actual[:3, :3].T)
    return np.concatenate((position, orientation)), float(np.linalg.norm(position)), float(np.linalg.norm(orientation))


def solve_dls(
    graph: KinematicGraph,
    target: np.ndarray,
    seed: Mapping[str, float],
    *,
    max_iterations: int = 300,
    position_tolerance: float = 1e-4,
    orientation_tolerance: float = 1e-3,
    damping: float = 0.05,
    orientation_scale: float = 0.25,
    max_step: float = 0.2,
    max_line_search: int = 8,
) -> IKResult:
    """Resuelve una pose completa y conserva la mejor postura hallada.

    La orientación se escala con un brazo virtual en metros por radián para
    combinarla con el error lineal. Una búsqueda lineal evita aceptar pasos que
    empeoren el residuo ponderado, y los límites URDF acotan cada candidato.
    """
    if target.shape != (4, 4) or not np.all(np.isfinite(target)):
        raise ValueError("La pose objetivo debe ser una matriz homogénea 4x4 finita")
    if max_iterations < 1 or damping <= 0.0 or orientation_scale <= 0.0 or max_step <= 0.0:
        raise ValueError("Iteraciones, amortiguación, escala angular y paso máximo deben ser positivos")

    joints = tuple(vertex.joint for vertex in graph.vertices)
    names = tuple(joint.name for joint in joints)
    q = np.array([float(seed[name]) for name in names], dtype=float)
    lower = np.array([joint.lower if joint.lower is not None else -np.inf for joint in joints])
    upper = np.array([joint.upper if joint.upper is not None else np.inf for joint in joints])
    if np.any(q < lower - 1e-9) or np.any(q > upper + 1e-9):
        raise ValueError("La semilla leída de /joint_states está fuera de los límites URDF")

    weights = np.diag([1.0, 1.0, 1.0, orientation_scale, orientation_scale, orientation_scale])
    best_q = q.copy()
    best_fk = forward_kinematics(graph, dict(zip(names, q)))
    best_error, best_position, best_orientation = pose_error(target, best_fk)
    best_cost = float(np.linalg.norm(weights @ best_error))
    damping_value = float(damping)

    for iteration in range(max_iterations + 1):
        current_fk = forward_kinematics(graph, dict(zip(names, q)))
        error, position_norm, orientation_norm = pose_error(target, current_fk)
        if position_norm <= position_tolerance and orientation_norm <= orientation_tolerance:
            return IKResult(names, q.copy(), "reached", iteration, position_norm,
                            orientation_norm, "Pose alcanzada dentro de las tolerancias.")
        if iteration == max_iterations:
            break

        jacobian = geometric_jacobian(graph, dict(zip(names, q))).matrix
        weighted_jacobian = weights @ jacobian
        weighted_error = weights @ error
        system = weighted_jacobian @ weighted_jacobian.T + damping_value**2 * np.eye(6)
        try:
            step = weighted_jacobian.T @ np.linalg.solve(system, weighted_error)
        except np.linalg.LinAlgError:
            step = weighted_jacobian.T @ np.linalg.lstsq(system, weighted_error, rcond=None)[0]
        max_component = float(np.max(np.abs(step))) if step.size else 0.0
        if max_component > max_step:
            step *= max_step / max_component

        accepted = False
        for backtrack in range(max_line_search):
            fraction = 0.5**backtrack
            candidate = np.clip(q + fraction * step, lower, upper)
            candidate_fk = forward_kinematics(graph, dict(zip(names, candidate)))
            candidate_error, candidate_position, candidate_orientation = pose_error(target, candidate_fk)
            candidate_cost = float(np.linalg.norm(weights @ candidate_error))
            if candidate_cost + 1e-12 < best_cost:
                best_q, best_fk = candidate.copy(), candidate_fk
                best_position, best_orientation = candidate_position, candidate_orientation
                best_cost = candidate_cost
            current_cost = float(np.linalg.norm(weighted_error))
            if candidate_cost < current_cost - 1e-12:
                q = candidate
                damping_value = max(float(damping) * 0.2, damping_value * 0.7)
                accepted = True
                break
        if not accepted:
            damping_value = min(damping_value * 2.0, 10.0)
            if float(np.linalg.norm(step)) < 1e-10:
                break

    # Return the best pose found, never the last possibly worse trial.
    final_error, best_position, best_orientation = pose_error(target, best_fk)
    del final_error
    return IKResult(
        names, best_q, "not_reached", min(max_iterations, iteration),
        best_position, best_orientation,
        "No se alcanzó la pose dentro de las tolerancias y límites configurados; "
        "se conserva la configuración con menor error ponderado encontrada.",
    )
