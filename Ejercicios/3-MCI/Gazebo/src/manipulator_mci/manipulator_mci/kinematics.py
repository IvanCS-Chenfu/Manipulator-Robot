"""Modelos DH1 fijos del apartado MCI; no se leen ni analizan archivos URDF."""

from __future__ import annotations

from dataclasses import dataclass
from math import cos, sin
from types import SimpleNamespace
from typing import Mapping

import numpy as np


@dataclass(frozen=True)
class DHRow:
    name: str
    kind: str
    a: float
    d: float
    alpha: float
    theta_offset: float = 0.0
    q_sign: float = 1.0
    lower: float = -6.283185307179586
    upper: float = 6.283185307179586


@dataclass(frozen=True)
class FixedDHModel:
    key: str
    rows: tuple[DHRow, ...]
    base: np.ndarray
    tool: np.ndarray

    @property
    def joint_names(self) -> tuple[str, ...]:
        return tuple(row.name for row in self.rows)

    @property
    def vertices(self):
        # Estructura pequeña compatible con los módulos de selección de rama.
        return tuple(SimpleNamespace(joint=SimpleNamespace(
            name=row.name, kind=row.kind, lower=row.lower, upper=row.upper,
        )) for row in self.rows)

    def _value_map(self, positions: Mapping[str, float] | np.ndarray) -> dict[str, float]:
        if isinstance(positions, np.ndarray):
            if positions.size != len(self.rows):
                raise ValueError(f"{self.key} requiere {len(self.rows)} valores articulares")
            return dict(zip(self.joint_names, map(float, positions)))
        missing = set(self.joint_names) - positions.keys()
        if missing:
            raise KeyError(f"Faltan valores articulares: {sorted(missing)}")
        return {name: float(positions[name]) for name in self.joint_names}

    def frames_and_axes(self, positions: Mapping[str, float] | np.ndarray):
        values = self._value_map(positions)
        transform = self.base.copy()
        axes = []
        for row in self.rows:
            origin = transform[:3, 3].copy()
            axis = transform[:3, 2].copy()
            axes.append((origin, axis))
            q = values[row.name]
            theta = row.theta_offset + (q if row.kind != "prismatic" else 0.0)
            d = row.d + (row.q_sign * q if row.kind == "prismatic" else 0.0)
            transform = transform @ dh1_transform(row.a, d, row.alpha, theta)
        return transform @ self.tool, axes

    def fk(self, positions: Mapping[str, float] | np.ndarray) -> np.ndarray:
        return self.frames_and_axes(positions)[0]

    def jacobian(self, positions: Mapping[str, float] | np.ndarray) -> np.ndarray:
        pose, axes = self.frames_and_axes(positions)
        columns = []
        for row, (origin, direction) in zip(self.rows, axes):
            if row.kind == "prismatic":
                columns.append(np.r_[row.q_sign * direction, np.zeros(3)])
            else:
                columns.append(np.r_[np.cross(direction, pose[:3, 3] - origin), direction])
        return np.column_stack(columns)


def dh1_transform(a: float, d: float, alpha: float, theta: float) -> np.ndarray:
    ct, st, ca, sa = cos(theta), sin(theta), cos(alpha), sin(alpha)
    return np.array([
        [ct, -st * ca, st * sa, a * ct],
        [st, ct * ca, -ct * sa, a * st],
        [0.0, sa, ca, d],
        [0.0, 0.0, 0.0, 1.0],
    ])


def _rx(angle: float) -> np.ndarray:
    c, s = cos(angle), sin(angle)
    return np.array([[1.0, 0.0, 0.0, 0.0],
                     [0.0, c, -s, 0.0],
                     [0.0, s, c, 0.0],
                     [0.0, 0.0, 0.0, 1.0]])


MODELS = {
    "scara_rrp": FixedDHModel("scara_rrp", (
        DHRow("joint1", "revolute", .250, 0.0, 0.0),
        DHRow("joint2", "revolute", .250, 0.0, 0.0),
        DHRow("joint3", "prismatic", 0.0, 0.0, 0.0, q_sign=-1.0,
              lower=0.0, upper=.245),
    ), np.eye(4), np.eye(4)),
    "ur5e": FixedDHModel("ur5e", (
        DHRow("shoulder_pan_joint", "revolute", 0.0, 0.0, np.pi / 2),
        DHRow("shoulder_lift_joint", "revolute", .4250, 0.0, 0.0, np.pi),
        DHRow("elbow_joint", "revolute", .3922, 0.0, 0.0),
        DHRow("wrist_1_joint", "revolute", 0.0, .1333, np.pi / 2, np.pi),
        DHRow("wrist_2_joint", "revolute", 0.0, .0997, np.pi / 2, np.pi),
        DHRow("wrist_3_joint", "revolute", 0.0, 0.0, 0.0),
    ), np.array([[-1., 0., 0., 0.], [0., -1., 0., 0.],
                 [0., 0., 1., .1625], [0., 0., 0., 1.]]),
       np.array([[-1., 0., 0., 0.], [0., -1., 0., 0.],
                 [0., 0., 1., .0996], [0., 0., 0., 1.]])),
    "kinova_gen3": FixedDHModel("kinova_gen3", (
        DHRow("joint_1", "continuous", 0.0, -.128380019743, np.pi / 2),
        DHRow("joint_2", "revolute", 0.0, -.011750772769, np.pi / 2, np.pi),
        DHRow("joint_3", "continuous", 0.0, -.420760023418, np.pi / 2, np.pi),
        DHRow("joint_4", "revolute", 0.0, -.012750765606, np.pi / 2, -np.pi),
        DHRow("joint_5", "continuous", 0.0, -.314360000644, np.pi / 2, np.pi),
        DHRow("joint_6", "revolute", 0.0, -.000350489103, np.pi / 2, -np.pi),
        DHRow("joint_7", "continuous", 0.0, 0.0, 0.0),
    ), np.array([[1., 0., 0., 0.], [0., -1., 0., 0.],
                 [0., 0., -1., .15643], [0., 0., 0., 1.]]),
       np.array([[-1., 0., 0., 0.], [0., 1., 0., 0.],
                 [0., 0., -1., -.167455], [0., 0., 0., 1.]])),
}


def get_model(robot: str) -> FixedDHModel:
    try:
        return MODELS[robot]
    except KeyError as error:
        raise ValueError(f"Robot no soportado: {robot}") from error


def direct_dh_fk(model: FixedDHModel, positions: Mapping[str, float]) -> np.ndarray:
    """Evalúa la cadena DH1 fija que pertenece al paquete de este apartado."""
    return model.fk(positions)


def geometric_jacobian(model: FixedDHModel, positions: Mapping[str, float]):
    """Devuelve un objeto con .matrix para reutilizar las ecuaciones del solver."""
    return SimpleNamespace(matrix=model.jacobian(positions))
