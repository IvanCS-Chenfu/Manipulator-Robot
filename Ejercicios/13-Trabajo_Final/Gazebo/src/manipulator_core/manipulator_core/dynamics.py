"""CRBA y RNEA para cadenas URDF con ramas terminales fijas."""

from __future__ import annotations

from dataclasses import dataclass
from math import cos, sin
import xml.etree.ElementTree as ET

import numpy as np

from .urdf_graph import MOVABLE_TYPES, _joint_spec, _origin_matrix, build_kinematic_graph


def _skew(vector: np.ndarray) -> np.ndarray:
    x, y, z = vector
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def _crm(vector: np.ndarray) -> np.ndarray:
    angular, linear = vector[:3], vector[3:]
    result = np.zeros((6, 6))
    result[:3, :3] = _skew(angular)
    result[3:, :3] = _skew(linear)
    result[3:, 3:] = _skew(angular)
    return result


def _rotation(axis: np.ndarray, angle: float) -> np.ndarray:
    k = _skew(axis)
    return np.eye(3) + sin(angle) * k + (1.0 - cos(angle)) * (k @ k)


def _motion_transform(parent_T_child: np.ndarray) -> np.ndarray:
    """Transforma velocidades espaciales angular-primero padre -> hijo."""
    rotation = parent_T_child[:3, :3]
    position = parent_T_child[:3, 3]
    result = np.zeros((6, 6))
    result[:3, :3] = rotation.T
    result[3:, :3] = -rotation.T @ _skew(position)
    result[3:, 3:] = rotation.T
    return result


def _spatial_inertia(link: ET.Element) -> np.ndarray:
    inertial = link.find("inertial")
    if inertial is None:
        return np.zeros((6, 6))
    mass_element = inertial.find("mass")
    tensor_element = inertial.find("inertia")
    if mass_element is None or tensor_element is None:
        raise ValueError(f"El link {link.get('name')!r} tiene inertial incompleto")
    mass = float(mass_element.get("value", "nan"))
    if not np.isfinite(mass) or mass < 0.0:
        raise ValueError(f"Masa no válida en el link {link.get('name')!r}")
    fields = {key: float(tensor_element.get(key, "nan")) for key in
              ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")}
    if not all(np.isfinite(value) for value in fields.values()):
        raise ValueError(f"Tensor de inercia incompleto en el link {link.get('name')!r}")
    inertia_inertial = np.array([
        [fields["ixx"], fields["ixy"], fields["ixz"]],
        [fields["ixy"], fields["iyy"], fields["iyz"]],
        [fields["ixz"], fields["iyz"], fields["izz"]],
    ])
    inertial_origin = _origin_matrix(inertial.find("origin"))
    rotation = inertial_origin[:3, :3]
    com = inertial_origin[:3, 3]
    inertia_link = rotation @ inertia_inertial @ rotation.T
    cross = _skew(com)
    result = np.zeros((6, 6))
    result[:3, :3] = inertia_link - mass * cross @ cross
    result[:3, 3:] = mass * cross
    result[3:, :3] = -mass * cross
    result[3:, 3:] = mass * np.eye(3)
    return result


@dataclass(frozen=True)
class _Body:
    link: str
    parent: int | None
    joint_name: str | None
    kind: str
    origin: np.ndarray
    axis: np.ndarray
    inertia: np.ndarray


@dataclass(frozen=True)
class DynamicsResult:
    joint_names: tuple[str, ...]
    mass_matrix: np.ndarray
    coriolis: np.ndarray
    gravity: np.ndarray
    damping_matrix: np.ndarray
    damping: np.ndarray
    torque: np.ndarray


class RigidBodyDynamics:
    """Modelo inicializado una vez desde URDF; evalúa CRBA/RNEA numéricamente."""

    def __init__(self, urdf_xml: str, base_link: str, tip_link: str) -> None:
        self.graph = build_kinematic_graph(urdf_xml, base_link, tip_link)
        self.joint_names = self.graph.joint_names
        root = ET.fromstring(urdf_xml)
        links = {element.get("name", ""): element for element in root.findall("link")}
        joint_elements = root.findall("joint")
        joints = [_joint_spec(element) for element in joint_elements]
        damping_by_name: dict[str, float] = {}
        for element in joint_elements:
            name = element.get("name", "")
            dynamics = element.find("dynamics")
            damping_text = dynamics.get("damping", "0") if dynamics is not None else "0"
            damping = float(damping_text)
            if not np.isfinite(damping) or damping < 0.0:
                raise ValueError(f"Amortiguamiento no válido en el joint {name!r}")
            damping_by_name[name] = damping
        self.damping_matrix = np.diag([damping_by_name[name] for name in self.joint_names])
        children: dict[str, list] = {}
        for joint in joints:
            children.setdefault(joint.parent, []).append(joint)
        selected = set(self.joint_names)
        bodies = [_Body(base_link, None, None, "fixed", np.eye(4), np.zeros(3),
                        _spatial_inertia(links[base_link]))]
        visited = {base_link}
        pending = [0]
        while pending:
            parent_index = pending.pop(0)
            parent_link = bodies[parent_index].link
            for joint in children.get(parent_link, []):
                if joint.child in visited:
                    raise ValueError(f"Ciclo o link repetido en URDF: {joint.child!r}")
                if joint.kind in MOVABLE_TYPES and joint.name not in selected:
                    raise ValueError(
                        f"El URDF contiene el joint móvil {joint.name!r} fuera de la cadena "
                        "base-efector seleccionada; no se omitirá su dinámica"
                    )
                if joint.child not in links:
                    raise ValueError(f"El joint {joint.name!r} referencia un link inexistente")
                body = _Body(joint.child, parent_index, joint.name, joint.kind,
                             joint.origin.copy(), joint.axis.copy(), _spatial_inertia(links[joint.child]))
                bodies.append(body)
                visited.add(joint.child)
                pending.append(len(bodies) - 1)
        found = {body.joint_name for body in bodies if body.joint_name in selected}
        missing = selected - found
        if missing:
            raise ValueError("No se pudieron incluir los joints seleccionados: " + ", ".join(sorted(missing)))
        # CRBA requiere una lista donde todo padre preceda a sus hijos. BFS arriba lo garantiza.
        self._bodies = tuple(bodies)
        self._joint_index = {name: index for index, name in enumerate(self.joint_names)}

    @property
    def dof(self) -> int:
        return len(self.joint_names)

    def _state_arrays(self, positions: dict[str, float], velocities: dict[str, float],
                      accelerations: dict[str, float]) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        expected = set(self.joint_names)
        for label, values in (("q", positions), ("q_dot", velocities), ("q_ddot", accelerations)):
            if set(values) != expected:
                missing, extra = expected - set(values), set(values) - expected
                raise ValueError(f"{label}: joints faltantes={sorted(missing)}, sobrantes={sorted(extra)}")
        arrays = tuple(np.asarray([mapping[name] for name in self.joint_names], dtype=float)
                       for mapping in (positions, velocities, accelerations))
        if any(not np.all(np.isfinite(array)) for array in arrays):
            raise ValueError("q, q_dot y q_ddot deben contener solo valores finitos")
        return arrays  # type: ignore[return-value]

    def _kinematics(self, q: np.ndarray) -> tuple[list[np.ndarray], list[np.ndarray | None]]:
        transforms = [np.eye(6)]
        subspaces: list[np.ndarray | None] = [None]
        for body in self._bodies[1:]:
            parent_T_child = body.origin.copy()
            subspace = None
            if body.kind in MOVABLE_TYPES:
                value = q[self._joint_index[body.joint_name]]
                if body.kind in {"revolute", "continuous"}:
                    parent_T_child[:3, :3] = body.origin[:3, :3] @ _rotation(body.axis, value)
                    subspace = np.r_[body.axis, np.zeros(3)]
                else:
                    parent_T_child[:3, 3] += body.origin[:3, :3] @ body.axis * value
                    subspace = np.r_[np.zeros(3), body.axis]
            transforms.append(_motion_transform(parent_T_child))
            subspaces.append(subspace)
        return transforms, subspaces

    def _rnea(self, q: np.ndarray, qd: np.ndarray, qdd: np.ndarray,
              gravity: np.ndarray) -> np.ndarray:
        xup, subspaces = self._kinematics(q)
        velocities = [np.zeros(6) for _ in self._bodies]
        accelerations = [np.zeros(6) for _ in self._bodies]
        accelerations[0] = np.r_[np.zeros(3), -gravity]
        forces = [np.zeros(6) for _ in self._bodies]
        for i, body in enumerate(self._bodies[1:], start=1):
            parent = body.parent
            velocity_parent = velocities[parent]
            acceleration_parent = accelerations[parent]
            velocity = xup[i] @ velocity_parent
            acceleration = xup[i] @ acceleration_parent
            if subspaces[i] is not None:
                index = self._joint_index[body.joint_name]
                joint_velocity = subspaces[i] * qd[index]
                velocity += joint_velocity
                acceleration += subspaces[i] * qdd[index] + _crm(velocity) @ joint_velocity
            velocities[i] = velocity
            accelerations[i] = acceleration
            inertia_velocity = body.inertia @ velocity
            forces[i] = body.inertia @ acceleration - _crm(velocity).T @ inertia_velocity
        efforts = np.zeros(self.dof)
        for i in range(len(self._bodies) - 1, 0, -1):
            body = self._bodies[i]
            subspace = subspaces[i]
            if subspace is not None:
                efforts[self._joint_index[body.joint_name]] = float(subspace @ forces[i])
            forces[body.parent] += xup[i].T @ forces[i]
        return efforts

    def _crba(self, q: np.ndarray) -> np.ndarray:
        xup, subspaces = self._kinematics(q)
        composite = [body.inertia.copy() for body in self._bodies]
        for i in range(len(self._bodies) - 1, 0, -1):
            composite[self._bodies[i].parent] += xup[i].T @ composite[i] @ xup[i]
        matrix = np.zeros((self.dof, self.dof))
        for i in range(1, len(self._bodies)):
            if subspaces[i] is None:
                continue
            col = self._joint_index[self._bodies[i].joint_name]
            force = composite[i] @ subspaces[i]
            matrix[col, col] = float(subspaces[i] @ force)
            cursor = i
            while self._bodies[cursor].parent is not None:
                force = xup[cursor].T @ force
                cursor = self._bodies[cursor].parent
                if subspaces[cursor] is not None:
                    row = self._joint_index[self._bodies[cursor].joint_name]
                    matrix[row, col] = matrix[col, row] = float(subspaces[cursor] @ force)
        return matrix

    def compute(self, positions: dict[str, float], velocities: dict[str, float],
                accelerations: dict[str, float], gravity: tuple[float, float, float] = (0.0, 0.0, -9.81)) -> DynamicsResult:
        q, qd, qdd = self._state_arrays(positions, velocities, accelerations)
        gravity_vector = np.asarray(gravity, dtype=float)
        if gravity_vector.shape != (3,) or not np.all(np.isfinite(gravity_vector)):
            raise ValueError("gravity debe contener tres componentes finitas expresadas en base_link")
        mass = self._crba(q)
        gravity_torque = self._rnea(q, np.zeros_like(q), np.zeros_like(q), gravity_vector)
        velocity_torque = self._rnea(q, qd, np.zeros_like(q), gravity_vector) - gravity_torque
        damping = self.damping_matrix @ qd
        torque = self._rnea(q, qd, qdd, gravity_vector) + damping
        return DynamicsResult(
            self.joint_names, mass, velocity_torque, gravity_torque,
            self.damping_matrix.copy(), damping, torque)

    def inverse_dynamics(self, positions: dict[str, float], velocities: dict[str, float],
                         accelerations: dict[str, float],
                         gravity: tuple[float, float, float] = (0.0, 0.0, -9.81)) -> np.ndarray:
        """Devuelve solo el esfuerzo RNEA, sin construir las salidas CRBA/coriolis.

        Es la ruta de tiempo real para controladores que únicamente necesitan tau.
        El resultado incluye el amortiguamiento viscoso declarado en el URDF, igual
        que ``compute(...).torque``.
        """
        q, qd, qdd = self._state_arrays(positions, velocities, accelerations)
        gravity_vector = np.asarray(gravity, dtype=float)
        if gravity_vector.shape != (3,) or not np.all(np.isfinite(gravity_vector)):
            raise ValueError("gravity debe contener tres componentes finitas expresadas en base_link")
        return self._rnea(q, qd, qdd, gravity_vector) + self.damping_matrix @ qd
