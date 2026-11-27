#!/usr/bin/env python3
"""Genera marcos articulares DH para tres robots.

Los datos de entrada son tablas nominales explícitas; el programa no carga ni
interpreta archivos URDF. En el repositorio de GitHub, las figuras se guardan
en Figuras/2-MCD.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from math import cos, pi, sin
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


ROOT = Path(__file__).resolve().parents[2]
FIGURES = ROOT / "Figuras" / "2-MCD"
COLORS = {"x": "#d1495b", "y": "#2a9d8f", "z": "#2878b5"}


@dataclass(frozen=True)
class DHRow:
    """Fila DH clásica: a, d, alpha, offset y tipo de articulación."""

    a: float
    d: float
    alpha: float
    offset: float = 0.0
    kind: str = "R"
    sign: float = 1.0


@dataclass(frozen=True)
class Robot:
    key: str
    name: str
    rows: tuple[DHRow, ...]
    base_alpha: float = 0.0


ROBOTS = {
    "scara": Robot(
        key="scara",
        name="SCARA RRP",
        rows=(
            DHRow(a=0.250, d=0.0, alpha=0.0),
            DHRow(a=0.250, d=0.0, alpha=0.0),
            # El desplazamiento positivo del actuador baja; q3=-recorrido.
            DHRow(a=0.0, d=0.0, alpha=0.0, kind="P", sign=-1.0),
        ),
    ),
    "ur5e": Robot(
        key="ur5e",
        name="UR5e",
        rows=(
            DHRow(0.0, 0.1625, pi / 2),
            DHRow(-0.4250, 0.0, 0.0),
            DHRow(-0.3922, 0.0, 0.0),
            DHRow(0.0, 0.1333, pi / 2),
            DHRow(0.0, 0.0997, -pi / 2),
            DHRow(0.0, 0.0996, 0.0),
        ),
    ),
    "gen3": Robot(
        key="gen3",
        name="Kinova Gen3 (7 DoF)",
        rows=(
            DHRow(0.0, -(0.1564 + 0.1284), pi / 2),
            DHRow(0.0, -(0.0054 + 0.0064), pi / 2, offset=pi),
            DHRow(0.0, -(0.2104 + 0.2104), pi / 2, offset=pi),
            DHRow(0.0, -(0.0064 + 0.0064), pi / 2, offset=pi),
            DHRow(0.0, -(0.2084 + 0.1059), pi / 2, offset=pi),
            DHRow(0.0, 0.0, pi / 2, offset=pi),
            DHRow(0.0, -(0.1059 + 0.0615), pi, offset=pi),
        ),
        base_alpha=pi,
    ),
}


def rx(angle: float) -> np.ndarray:
    c, s = cos(angle), sin(angle)
    return np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1]], dtype=float)


def rz(angle: float) -> np.ndarray:
    c, s = cos(angle), sin(angle)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], dtype=float)


def tx(distance: float) -> np.ndarray:
    result = np.eye(4)
    result[0, 3] = distance
    return result


def tz(distance: float) -> np.ndarray:
    result = np.eye(4)
    result[2, 3] = distance
    return result


def classical_transform(row: DHRow, q: float = 0.0) -> np.ndarray:
    theta = row.offset + (q if row.kind == "R" else 0.0)
    d = row.d + (row.sign * q if row.kind == "P" else 0.0)
    return rz(theta) @ tz(d) @ tx(row.a) @ rx(row.alpha)


def modified_transform(
    row: DHRow, a_previous: float, alpha_previous: float, q: float = 0.0
) -> np.ndarray:
    """Transformación Craig: Rx(alpha[i-1]) Tx(a[i-1]) Rz(theta[i]) Tz(d[i])."""
    theta = row.offset + (q if row.kind == "R" else 0.0)
    d = row.d + (row.sign * q if row.kind == "P" else 0.0)
    return rx(alpha_previous) @ tx(a_previous) @ rz(theta) @ tz(d)


def unit(vector: np.ndarray) -> np.ndarray:
    length = np.linalg.norm(vector)
    if length < 1e-10:
        raise ValueError("No se puede normalizar un vector nulo")
    return vector / length


def make_axes(robot: Robot) -> tuple[list[np.ndarray], list[np.ndarray], list[np.ndarray]]:
    """Devuelve puntos/ejes articulares y las matrices de DH clásica en q=0."""
    transform = rx(robot.base_alpha)
    origins: list[np.ndarray] = []
    directions: list[np.ndarray] = []
    frames = [transform.copy()]
    for row in robot.rows:
        origins.append(transform[:3, 3].copy())
        directions.append(unit(transform[:3, 2].copy()))
        transform = transform @ classical_transform(row)
        frames.append(transform.copy())
    return origins, directions, frames


def modified_frames(robot: Robot) -> list[np.ndarray]:
    """Genera los marcos directamente desde la tabla DH modificada de Craig."""
    base = rx(robot.base_alpha)
    frames = [base]
    for index, row in enumerate(robot.rows):
        previous = robot.rows[index - 1] if index else None
        a_previous = previous.a if previous else 0.0
        alpha_previous = previous.alpha if previous else 0.0
        transform = modified_transform(row, a_previous, alpha_previous)
        frames.append(frames[-1] @ transform)
    # La última torsión clásica se representa como un marco fijo hacia la interfaz.
    tool = rx(robot.rows[-1].alpha)
    if not np.allclose(tool, np.eye(4)):
        frames.append(frames[-1] @ tool)
    return frames


def save_figure(fig: plt.Figure, filename: str) -> None:
    FIGURES.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIGURES / filename, dpi=220, bbox_inches="tight", facecolor="white")
    plt.close(fig)


def setup_3d(ax: plt.Axes, points: np.ndarray, title: str) -> None:
    ax.set_title(title, pad=14, fontsize=13, weight="bold")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_zlabel("z (m)")
    ax.view_init(elev=24, azim=-58)
    ax.grid(True, alpha=0.2)
    if len(points):
        center = (points.max(axis=0) + points.min(axis=0)) / 2
        span = max(float(np.ptp(points, axis=0).max()), 0.25)
        radius = span * 0.68
        ax.set_xlim(center[0] - radius, center[0] + radius)
        ax.set_ylim(center[1] - radius, center[1] + radius)
        ax.set_zlim(center[2] - radius, center[2] + radius)
        ax.set_box_aspect((1, 1, 1))


def draw_axes(ax: plt.Axes, frame: np.ndarray, length: float, label: str, index: int = 0) -> None:
    origin = frame[:3, 3]
    for axis_index, axis in enumerate(("x", "y", "z")):
        vector = frame[:3, axis_index] * length
        ax.quiver(*origin, *vector, color=COLORS[axis], linewidth=1.8, arrow_length_ratio=0.16)
    ax.scatter(*origin, color="#202124", s=12, depthshade=False)
    # Desplaza las etiquetas alrededor del eje para que no se tapen en Gen3.
    angle = index * 2.0 * pi / 7.0
    vertical_side = 0.55 if index % 2 == 0 else -0.55
    label_offset = np.array([cos(angle), sin(angle), vertical_side]) * length * 0.8
    ax.text(*(origin + label_offset), label, fontsize=8, weight="bold",
            bbox={"facecolor": "white", "edgecolor": "none", "alpha": 0.72, "pad": 1.0})


def draw_robot_skeleton(ax: plt.Axes, origins: list[np.ndarray], endpoint: np.ndarray) -> np.ndarray:
    points = np.vstack([*origins, endpoint])
    ax.plot(points[:, 0], points[:, 1], points[:, 2], color="#536273", linewidth=3, marker="o", markersize=4)
    for index, point in enumerate(origins, 1):
        ax.text(*point, f"  J{index}", fontsize=8, color="#263238")
    return points


def frame_diagram(robot: Robot, origins: list[np.ndarray], directions: list[np.ndarray], convention: str) -> None:
    _, _, classical = make_axes(robot)
    frames = classical if convention == "dh1" else modified_frames(robot)
    terminal = classical[-1][:3, 3]
    points = np.vstack([*origins, terminal, *[frame[:3, 3] for frame in frames]])
    fig = plt.figure(figsize=(10.5, 8))
    ax = fig.add_subplot(111, projection="3d")
    draw_robot_skeleton(ax, origins, terminal)
    setup_3d(ax, points, f"{robot.name} · {'DH clásica (DH1)' if convention == 'dh1' else 'DH modificada (DH2)'}")
    axis_length = max(float(np.ptp(points, axis=0).max()), 0.3) * (0.12 if len(origins) > 5 else 0.18)
    labels = [f"F{index}" for index in range(len(frames) - 1)] + ["E"]
    for index, (frame, label) in enumerate(zip(frames, labels)):
        draw_axes(ax, frame, axis_length, label, index)
    fig.text(0.5, 0.02, "q = 0 · x rojo, y verde, z azul · ejes de los joints y marcos asignados según la convención indicada", ha="center", fontsize=9)
    fig.tight_layout(rect=(0, 0.05, 1, 0.95))
    save_figure(fig, f"{robot.key}_{convention}_marcos.png")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot", choices=[*ROBOTS, "todos"], default="todos")
    parser.add_argument("--metodo", choices=["dh1", "dh2", "todos"], default="todos")
    args = parser.parse_args()
    robots = ROBOTS.values() if args.robot == "todos" else (ROBOTS[args.robot],)
    methods = ("dh1", "dh2") if args.metodo == "todos" else (args.metodo,)
    for robot in robots:
        origins, directions, frames = make_axes(robot)
        for method in methods:
            frame_diagram(robot, origins, directions, method)
    print(f"Figuras guardadas en: {FIGURES}")
    print("Se generaron los marcos DH de tablas nominales en q=0; no se carga ningún URDF.")


if __name__ == "__main__":
    main()
