"""Composición de MCD con DH clásica (DH1) o modificada de Craig (DH2)."""

from __future__ import annotations

from dataclasses import dataclass
from math import cos, sin
from typing import Mapping

import numpy as np

from .urdf_graph import KinematicGraph, JointSpec


@dataclass(frozen=True)
class DHRow:
    joint_name: str
    kind: str
    a: float
    d: float
    alpha: float
    theta_offset: float


@dataclass(frozen=True)
class DHChain:
    convention: str
    rows: tuple[DHRow, ...]
    base_to_frame0: np.ndarray
    frame_n_to_tip: np.ndarray
    graph: KinematicGraph


@dataclass(frozen=True)
class MCDResult:
    frames_in_base: tuple[np.ndarray, ...]
    end_effector_in_base: np.ndarray


def _rx(angle: float) -> np.ndarray:
    c, s = cos(angle), sin(angle)
    return np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1]], dtype=float)


def _rz(angle: float) -> np.ndarray:
    c, s = cos(angle), sin(angle)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], dtype=float)


def _tx(distance: float) -> np.ndarray:
    result = np.eye(4)
    result[0, 3] = distance
    return result


def _tz(distance: float) -> np.ndarray:
    result = np.eye(4)
    result[2, 3] = distance
    return result


def dh1_transform(row: DHRow, q: float) -> np.ndarray:
    """Matriz clásica: Rz(theta) Tz(d) Tx(a) Rx(alpha)."""
    theta = row.theta_offset + (q if row.kind in {"revolute", "continuous"} else 0.0)
    d = row.d + (q if row.kind == "prismatic" else 0.0)
    return _rz(theta) @ _tz(d) @ _tx(row.a) @ _rx(row.alpha)


def dh2_transform(row: DHRow, q: float) -> np.ndarray:
    """Matriz modificada de Craig: Rx(alpha) Tx(a) Rz(theta) Tz(d)."""
    theta = row.theta_offset + (q if row.kind in {"revolute", "continuous"} else 0.0)
    d = row.d + (q if row.kind == "prismatic" else 0.0)
    return _rx(row.alpha) @ _tx(row.a) @ _rz(theta) @ _tz(d)


def build_dh_chain(graph: KinematicGraph, convention: str) -> DHChain:
    """Asigna una tabla DH a la cadena y conserva base/herramienta fijas."""
    convention = convention.lower()
    if convention not in {"dh1", "dh2"}:
        raise ValueError("dh_convention debe ser 'dh1' o 'dh2'")

    classical_rows: list[DHRow] = []
    relation_by_source = {edge.source_joint: edge for edge in graph.edges}
    for index, vertex in enumerate(graph.vertices):
        relation = relation_by_source.get(vertex.joint.name)
        if relation is None:
            # El último joint gira/desplaza en su eje; el origen fijo al efector
            # queda recogido en frame_n_to_tip.
            classical_rows.append(
                DHRow(vertex.joint.name, vertex.joint.kind, 0.0, 0.0, 0.0, 0.0)
            )
        else:
            classical_rows.append(
                DHRow(
                    joint_name=vertex.joint.name,
                    kind=vertex.joint.kind,
                    a=relation.a,
                    d=relation.d,
                    alpha=relation.alpha,
                    theta_offset=relation.theta_offset,
                )
            )

    # En esta asignación, la última fila y el marco base no desplazan los
    # extremos al pasar a Craig: a_n=alpha_n=a_0=alpha_0=0.
    base = graph.base_to_dh0.copy()
    if convention == "dh1":
        rows = tuple(classical_rows)
        transform = base.copy()
        for row in rows:
            transform = transform @ dh1_transform(row, 0.0)
    else:
        modified_rows: list[DHRow] = []
        previous_a = previous_alpha = 0.0
        for row in classical_rows:
            modified_rows.append(
                DHRow(
                    joint_name=row.joint_name,
                    kind=row.kind,
                    a=previous_a,
                    d=row.d,
                    alpha=previous_alpha,
                    theta_offset=row.theta_offset,
                )
            )
            previous_a, previous_alpha = row.a, row.alpha
        rows = tuple(modified_rows)
        transform = base.copy()
        for row in rows:
            transform = transform @ dh2_transform(row, 0.0)

    frame_n_to_tip = np.linalg.inv(transform) @ graph.tip_pose_at_zero
    return DHChain(convention, rows, base, frame_n_to_tip, graph)


def forward_kinematics(chain: DHChain, positions: Mapping[str, float]) -> MCDResult:
    """Evalúa todos los marcos DH y la pose del efector desde el estado articular."""
    transform = chain.base_to_frame0.copy()
    frames = [transform.copy()]
    matrix = dh1_transform if chain.convention == "dh1" else dh2_transform
    for row in chain.rows:
        q = positions[row.joint_name]
        transform = transform @ matrix(row, q)
        frames.append(transform.copy())
    end_effector = transform @ chain.frame_n_to_tip
    return MCDResult(tuple(frames), end_effector)


def direct_urdf_fk(graph: KinematicGraph, positions: Mapping[str, float]) -> np.ndarray:
    """Referencia independiente: evalúa directamente origen/eje de cada URDF joint."""
    transform = np.eye(4)
    for joint in graph.fixed_and_movable_chain:
        transform = transform @ joint.origin
        if joint.kind == "fixed":
            continue
        q = positions[joint.name]
        motion = _joint_motion(joint, q)
        transform = transform @ motion
    return transform


def _joint_motion(joint: JointSpec, q: float) -> np.ndarray:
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
