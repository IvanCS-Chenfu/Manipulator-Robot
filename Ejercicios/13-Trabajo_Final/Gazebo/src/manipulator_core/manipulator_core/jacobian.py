"""Cálculo geométrico del Jacobiano desde la cadena URDF seleccionada."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Mapping

import numpy as np

from .urdf_graph import KinematicGraph, joint_motion


@dataclass(frozen=True)
class JacobianResult:
    """Jacobiano espacial expresado en la base, con orden lineal/angular."""

    joint_names: tuple[str, ...]
    matrix: np.ndarray


def geometric_jacobian(
    graph: KinematicGraph, positions: Mapping[str, float]
) -> JacobianResult:
    """Evalúa J(q) recorriendo los joints URDF desde ``base_link`` hasta ``tip_link``.

    Cada origen y eje se transforma en la configuración actual. Las columnas
    revolutas son ``[z × (p_E - o); z]`` y las prismáticas ``[z; 0]``.
    La salida usa filas ``[vx, vy, vz, wx, wy, wz]`` en el marco de la base.
    """
    transform = np.eye(4)
    columns: list[tuple[str, str, np.ndarray, np.ndarray]] = []

    for joint in graph.fixed_and_movable_chain:
        transform = transform @ joint.origin
        if joint.kind == "fixed":
            continue
        if joint.name not in positions:
            raise KeyError(f"Falta la posición del joint {joint.name!r}")

        origin = transform[:3, 3].copy()
        axis = transform[:3, :3] @ joint.axis
        axis_norm = float(np.linalg.norm(axis))
        if axis_norm < 1e-12:
            raise ValueError(f"El eje actual del joint {joint.name!r} es nulo")
        axis /= axis_norm
        columns.append((joint.name, joint.kind, origin, axis))
        transform = transform @ joint_motion(joint, float(positions[joint.name]))

    if not columns:
        raise ValueError("La cadena seleccionada no contiene joints móviles")

    tip_position = transform[:3, 3]
    matrix = np.zeros((6, len(columns)), dtype=float)
    for index, (_name, kind, origin, axis) in enumerate(columns):
        if kind in {"revolute", "continuous"}:
            matrix[:3, index] = np.cross(axis, tip_position - origin)
            matrix[3:, index] = axis
        elif kind == "prismatic":
            matrix[:3, index] = axis
        else:
            raise ValueError(f"Tipo de joint móvil no admitido: {kind!r}")

    return JacobianResult(tuple(column[0] for column in columns), matrix)
