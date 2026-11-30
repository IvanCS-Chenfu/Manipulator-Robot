"""Lectura del tramo serial de un URDF y construcción de su grafo articular."""

from __future__ import annotations

from dataclasses import dataclass
from math import cos, sin
from typing import Iterable
import xml.etree.ElementTree as ET

import numpy as np


MOVABLE_TYPES = {"revolute", "continuous", "prismatic"}


@dataclass(frozen=True)
class JointSpec:
    name: str
    kind: str
    parent: str
    child: str
    origin: np.ndarray
    axis: np.ndarray
    lower: float | None = None
    upper: float | None = None


@dataclass(frozen=True)
class JointVertex:
    """Vértice del grafo: un joint móvil y su eje en la postura cero."""

    joint: JointSpec
    origin_in_base: np.ndarray
    axis_in_base: np.ndarray


@dataclass(frozen=True)
class DHRelation:
    """Arista dirigida entre dos joints consecutivos de la cadena serial."""

    source_joint: str
    target_joint: str
    a: float
    d: float
    alpha: float
    theta_offset: float


@dataclass(frozen=True)
class KinematicGraph:
    links: tuple[str, ...]
    fixed_and_movable_chain: tuple[JointSpec, ...]
    vertices: tuple[JointVertex, ...]
    edges: tuple[DHRelation, ...]
    base_link: str
    tip_link: str
    base_to_dh0: np.ndarray
    tip_pose_at_zero: np.ndarray

    @property
    def joint_names(self) -> tuple[str, ...]:
        return tuple(vertex.joint.name for vertex in self.vertices)


def _numbers(text: str | None, count: int, default: Iterable[float]) -> tuple[float, ...]:
    if text is None or not text.strip():
        return tuple(default)
    values = tuple(float(value) for value in text.split())
    if len(values) != count:
        raise ValueError(f"Se esperaban {count} valores, pero se recibieron {len(values)}: {text!r}")
    return values


def _origin_matrix(element: ET.Element | None) -> np.ndarray:
    if element is None:
        xyz, rpy = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
    else:
        xyz = _numbers(element.get("xyz"), 3, (0.0, 0.0, 0.0))
        rpy = _numbers(element.get("rpy"), 3, (0.0, 0.0, 0.0))
    roll, pitch, yaw = rpy
    cr, sr = cos(roll), sin(roll)
    cp, sp = cos(pitch), sin(pitch)
    cy, sy = cos(yaw), sin(yaw)
    rotation = np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=float,
    )
    result = np.eye(4)
    result[:3, :3] = rotation
    result[:3, 3] = xyz
    return result


def _joint_spec(element: ET.Element) -> JointSpec:
    parent = element.find("parent")
    child = element.find("child")
    if parent is None or child is None:
        raise ValueError(f"El joint {element.get('name')!r} no declara parent y child")
    kind = element.get("type", "")
    if kind not in MOVABLE_TYPES | {"fixed"}:
        raise ValueError(
            f"Joint {element.get('name')!r}: tipo {kind!r} no admitido; "
            "se admiten fixed, revolute, continuous y prismatic"
        )
    axis = np.array(_numbers(element.find("axis").get("xyz") if element.find("axis") is not None else None,
                             3, (1.0, 0.0, 0.0)), dtype=float)
    if kind in MOVABLE_TYPES:
        norm = float(np.linalg.norm(axis))
        if norm < 1e-12:
            raise ValueError(f"El eje del joint {element.get('name')!r} es nulo")
        axis /= norm
    limit = element.find("limit")
    lower = float(limit.get("lower")) if limit is not None and limit.get("lower") is not None else None
    upper = float(limit.get("upper")) if limit is not None and limit.get("upper") is not None else None
    return JointSpec(
        name=element.get("name", ""),
        kind=kind,
        parent=parent.get("link", ""),
        child=child.get("link", ""),
        origin=_origin_matrix(element.find("origin")),
        axis=axis,
        lower=lower,
        upper=upper,
    )


def _unit(vector: np.ndarray, description: str) -> np.ndarray:
    norm = float(np.linalg.norm(vector))
    if norm < 1e-12:
        raise ValueError(f"No se puede definir {description}: vector nulo")
    return vector / norm


def _common_normal(
    point0: np.ndarray, axis0: np.ndarray, point1: np.ndarray, axis1: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    """Normal común orientada del eje 0 al eje 1 y sus dos puntos de corte."""
    delta = point1 - point0
    cosine = float(np.dot(axis0, axis1))
    denominator = 1.0 - cosine * cosine
    if denominator > 1e-10:
        s = (float(np.dot(delta, axis0)) - cosine * float(np.dot(delta, axis1))) / denominator
        t = (cosine * float(np.dot(delta, axis0)) - float(np.dot(delta, axis1))) / denominator
        foot0 = point0 + s * axis0
        foot1 = point1 + t * axis1
        normal = foot1 - foot0
        distance = float(np.linalg.norm(normal))
        if distance > 1e-10:
            return normal / distance, foot0, foot1, distance
        # Ejes que se cortan: la dirección de la normal común no es única.
        x_axis = _unit(np.cross(axis0, axis1), "el eje x DH de ejes que se cortan")
        intersection = 0.5 * (foot0 + foot1)
        return x_axis, intersection, intersection, 0.0

    # Ejes paralelos: la separación perpendicular fija la normal común.
    normal = delta - float(np.dot(delta, axis0)) * axis0
    distance = float(np.linalg.norm(normal))
    if distance > 1e-10:
        x_axis = normal / distance
        foot0 = point0
        foot1 = point1 - float(np.dot(delta, axis0)) * axis0
        return x_axis, foot0, foot1, distance

    # Ejes coincidentes: se elige una normal determinista perpendicular al eje.
    reference = np.array([1.0, 0.0, 0.0])
    if abs(float(np.dot(reference, axis0))) > 0.9:
        reference = np.array([0.0, 1.0, 0.0])
    x_axis = _unit(reference - float(np.dot(reference, axis0)) * axis0, "el eje x DH")
    return x_axis, point0, point0, 0.0


def _frame(origin: np.ndarray, x_axis: np.ndarray, z_axis: np.ndarray) -> np.ndarray:
    x_axis = _unit(x_axis, "el eje x del marco DH")
    z_axis = _unit(z_axis, "el eje z del marco DH")
    y_axis = _unit(np.cross(z_axis, x_axis), "el eje y del marco DH")
    x_axis = _unit(np.cross(y_axis, z_axis), "el eje x ortogonal del marco DH")
    result = np.eye(4)
    result[:3, 0] = x_axis
    result[:3, 1] = y_axis
    result[:3, 2] = z_axis
    result[:3, 3] = origin
    return result


def build_kinematic_graph(urdf_xml: str, base_link: str, tip_link: str) -> KinematicGraph:
    """Lee un tramo URDF serial y asigna ejes DH a sus joints móviles.

    La conversión actual admite cadenas seriales con joints fixed, revolute,
    continuous y prismatic. Los nodos son los joints móviles; las aristas
    dirigidas contienen la relación DH entre joints consecutivos.
    """
    root = ET.fromstring(urdf_xml)
    if root.tag != "robot":
        raise ValueError("La raíz del documento no es <robot>")
    links = tuple(element.get("name", "") for element in root.findall("link"))
    if base_link not in links or tip_link not in links:
        raise ValueError(f"Base o efector no existe: base={base_link!r}, tip={tip_link!r}")
    all_joints = [_joint_spec(element) for element in root.findall("joint")]
    child_to_joint: dict[str, JointSpec] = {}
    for joint in all_joints:
        if joint.child in child_to_joint:
            raise ValueError(f"El link {joint.child!r} tiene más de un joint padre")
        child_to_joint[joint.child] = joint

    reverse_chain: list[JointSpec] = []
    cursor = tip_link
    visited = {cursor}
    while cursor != base_link:
        joint = child_to_joint.get(cursor)
        if joint is None:
            raise ValueError(f"No existe una ruta desde {base_link!r} hasta {tip_link!r}")
        reverse_chain.append(joint)
        cursor = joint.parent
        if cursor in visited:
            raise ValueError("El árbol URDF contiene un ciclo en la cadena seleccionada")
        visited.add(cursor)
    chain = tuple(reversed(reverse_chain))
    movable = tuple(joint for joint in chain if joint.kind in MOVABLE_TYPES)
    if not movable:
        raise ValueError("La cadena seleccionada no contiene joints móviles")

    transform = np.eye(4)
    vertices: list[JointVertex] = []
    tip_pose = np.eye(4)
    for joint in chain:
        transform = transform @ joint.origin
        if joint.kind in MOVABLE_TYPES:
            axis_base = transform[:3, :3] @ joint.axis
            vertices.append(
                JointVertex(
                    joint=joint,
                    origin_in_base=transform[:3, 3].copy(),
                    axis_in_base=_unit(axis_base, f"el eje de {joint.name}"),
                )
            )
    tip_pose = transform

    # Construye una asignación DH1 desde las líneas de eje de joints consecutivos.
    pair_data: list[tuple[np.ndarray, np.ndarray, np.ndarray, float]] = []
    for left, right in zip(vertices, vertices[1:]):
        pair_data.append(
            _common_normal(
                left.origin_in_base,
                left.axis_in_base,
                right.origin_in_base,
                right.axis_in_base,
            )
        )

    if pair_data:
        x0 = pair_data[0][0]
    else:
        axis = vertices[0].axis_in_base
        reference = np.array([1.0, 0.0, 0.0])
        if abs(float(np.dot(reference, axis))) > 0.9:
            reference = np.array([0.0, 1.0, 0.0])
        x0 = _unit(reference - float(np.dot(reference, axis)) * axis, "el primer eje x DH")
    base_to_dh0 = _frame(vertices[0].origin_in_base, x0, vertices[0].axis_in_base)

    edges: list[DHRelation] = []
    previous_origin = vertices[0].origin_in_base
    previous_x = x0
    for index, (left, right, data) in enumerate(zip(vertices, vertices[1:], pair_data)):
        x_axis, _foot_left, foot_right, distance = data
        z_axis = left.axis_in_base
        d = float(np.dot(foot_right - previous_origin, z_axis))
        alpha = float(
            np.arctan2(
                np.dot(x_axis, np.cross(left.axis_in_base, right.axis_in_base)),
                np.dot(left.axis_in_base, right.axis_in_base),
            )
        )
        y_previous = _unit(np.cross(z_axis, previous_x), "el eje y previo")
        theta = float(
            np.arctan2(np.dot(y_previous, x_axis), np.dot(previous_x, x_axis))
        )
        edges.append(
            DHRelation(
                source_joint=left.joint.name,
                target_joint=right.joint.name,
                a=distance,
                d=d,
                alpha=alpha,
                theta_offset=theta,
            )
        )
        previous_origin = foot_right
        previous_x = x_axis

    return KinematicGraph(
        links=links,
        fixed_and_movable_chain=chain,
        vertices=tuple(vertices),
        edges=tuple(edges),
        base_link=base_link,
        tip_link=tip_link,
        base_to_dh0=base_to_dh0,
        tip_pose_at_zero=tip_pose,
    )


def joint_motion(joint: JointSpec, q: float) -> np.ndarray:
    """Transformación de movimiento de un joint URDF en su eje local."""
    if joint.kind in {"revolute", "continuous"}:
        x, y, z = joint.axis
        c, s = cos(q), sin(q)
        one_c = 1.0 - c
        rotation = np.array(
            [
                [c + x * x * one_c, x * y * one_c - z * s, x * z * one_c + y * s],
                [y * x * one_c + z * s, c + y * y * one_c, y * z * one_c - x * s],
                [z * x * one_c - y * s, z * y * one_c + x * s, c + z * z * one_c],
            ],
            dtype=float,
        )
        result = np.eye(4)
        result[:3, :3] = rotation
        return result
    if joint.kind == "prismatic":
        result = np.eye(4)
        result[:3, 3] = joint.axis * q
        return result
    return np.eye(4)


def forward_kinematics(graph: KinematicGraph, positions: dict[str, float]) -> np.ndarray:
    """Pose base-efector evaluada directamente en la cadena URDF."""
    transform = np.eye(4)
    for joint in graph.fixed_and_movable_chain:
        transform = transform @ joint.origin
        if joint.kind != "fixed":
            if joint.name not in positions:
                raise KeyError(f"Falta la posición del joint {joint.name!r}")
            transform = transform @ joint_motion(joint, float(positions[joint.name]))
    return transform
