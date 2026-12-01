"""Genera gráficas cartesianas, articulares y de esfuerzo desde los CSV ROS."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def read_csv(path: Path) -> dict[str, np.ndarray]:
    with path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise ValueError(f"El registro está vacío: {path}")
    result: dict[str, np.ndarray] = {}
    for key in rows[0]:
        try:
            result[key] = np.asarray([float(row[key]) for row in rows], dtype=float)
        except (ValueError, TypeError):
            continue
    return result


def require(data: dict[str, np.ndarray], names: list[str], path: Path) -> None:
    missing = [name for name in names if name not in data]
    if missing:
        raise ValueError(f"Faltan columnas en {path}: {', '.join(missing)}")


def plot_cartesian(data: dict[str, np.ndarray], prefix: Path, robot: str) -> list[Path]:
    required = ["time_s", "position_error_m", "orientation_error_rad"]
    for axis in "xyz":
        required.extend((f"{axis}_ref_m", f"{axis}_measured_m", f"{axis}_fk_ref_m"))
    for angle in ("roll", "pitch", "yaw"):
        required.extend((f"{angle}_ref_rad", f"{angle}_measured_rad", f"{angle}_fk_ref_rad"))
    require(data, required, prefix)
    outputs = []

    fig, axes = plt.subplots(6, 1, figsize=(10, 13), sharex=True, constrained_layout=True)
    labels = (("x", "x [m]", "m"), ("y", "y [m]", "m"), ("z", "z [m]", "m"),
              ("roll", "roll [rad]", "rad"), ("pitch", "pitch [rad]", "rad"),
              ("yaw", "yaw [rad]", "rad"))
    for axis, (key, ylabel, unit) in zip(axes, labels):
        suffix = "_m" if unit == "m" else "_rad"
        desired = data[f"{key}_ref{suffix}"]
        measured = data[f"{key}_measured{suffix}"]
        reference = data[f"{key}_fk_ref{suffix}"]
        if unit == "rad":
            desired, measured, reference = (np.unwrap(series) for series in (desired, measured, reference))
        axis.plot(data["time_s"], desired, label="Pose cartesiana deseada")
        axis.plot(data["time_s"], reference, "--", label="MCD de referencia articular")
        axis.plot(data["time_s"], measured, label="Pose medida en Gazebo")
        axis.set_ylabel(ylabel)
        axis.grid(True, alpha=0.3)
    axes[0].legend(loc="best")
    axes[-1].set_xlabel("Tiempo [s]")
    fig.suptitle(f"Seguimiento cartesiano — {robot}")
    position_path = prefix.with_name(prefix.name + "_cartesiana.png")
    fig.savefig(position_path, dpi=160)
    plt.close(fig)
    outputs.append(position_path)

    fig, axes = plt.subplots(2, 1, figsize=(10, 6), sharex=True, constrained_layout=True)
    axes[0].plot(data["time_s"], data["position_error_m"], label="Error medido")
    axes[0].plot(data["time_s"], data["path_deviation_m"], "--", label="Desviación de interpolación")
    axes[0].set_ylabel("Error de posición [m]")
    axes[0].legend(loc="best")
    axes[1].plot(data["time_s"], data["orientation_error_rad"], label="Error medido")
    axes[1].plot(data["time_s"], data["path_deviation_rad"], "--", label="Desviación de interpolación")
    axes[1].set_ylabel("Error de orientación [rad]")
    axes[1].set_xlabel("Tiempo [s]")
    axes[1].legend(loc="best")
    for axis in axes:
        axis.grid(True, alpha=0.3)
    fig.suptitle(f"Errores y ajuste de la trayectoria — {robot}")
    error_path = prefix.with_name(prefix.name + "_errores_cartesianos.png")
    fig.savefig(error_path, dpi=160)
    plt.close(fig)
    outputs.append(error_path)
    return outputs


def plot_joints(data: dict[str, np.ndarray], prefix: Path, robot: str) -> list[Path]:
    joint_names = [name.removeprefix("q_ref:") for name in data if name.startswith("q_ref:")]
    if not joint_names or "time_wall_s" not in data:
        raise ValueError("El CSV articular no contiene time_wall_s y q_ref:<joint>")
    require(data, [f"q:{name}" for name in joint_names], prefix)
    outputs = []

    columns = 2
    rows = (len(joint_names) + columns - 1) // columns
    fig, axes = plt.subplots(rows, columns, figsize=(12, max(4, rows * 2.8)),
                             sharex=True, constrained_layout=True)
    axes = np.asarray(axes).reshape(-1)
    time_values = data["time_wall_s"] - data["time_wall_s"][0]
    for axis, name in zip(axes, joint_names):
        axis.plot(time_values, data[f"q_ref:{name}"], label="Deseada")
        axis.plot(time_values, data[f"q:{name}"], label="Medida")
        axis.set_title(name)
        axis.set_ylabel("q [rad o m]")
        axis.grid(True, alpha=0.3)
    for axis in axes[len(joint_names):]:
        axis.set_visible(False)
    axes[0].legend(loc="best")
    for axis in axes[-columns:]:
        if axis.get_visible():
            axis.set_xlabel("Tiempo [s]")
    fig.suptitle(f"Seguimiento articular por torque — {robot}")
    tracking_path = prefix.with_name(prefix.name + "_articular.png")
    fig.savefig(tracking_path, dpi=160)
    plt.close(fig)
    outputs.append(tracking_path)

    effort_columns = [name for name in data if name.startswith("tau_gazebo:")]
    if effort_columns:
        fig, axis = plt.subplots(figsize=(10, 5), constrained_layout=True)
        for column in effort_columns:
            axis.plot(time_values, data[column], label=column.removeprefix("tau_gazebo:"))
        axis.set_title(f"Esfuerzo aplicado en Gazebo — {robot}")
        axis.set_xlabel("Tiempo [s]")
        axis.set_ylabel("Esfuerzo [N·m o N]")
        axis.grid(True, alpha=0.3)
        axis.legend(loc="best", ncol=2)
        effort_path = prefix.with_name(prefix.name + "_esfuerzos.png")
        fig.savefig(effort_path, dpi=160)
        plt.close(fig)
        outputs.append(effort_path)
    return outputs


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cartesian_csv", type=Path, help="CSV de pose y error cartesianos")
    parser.add_argument("joint_csv", type=Path, help="CSV de este paquete con estados y esfuerzos articulares")
    parser.add_argument("--output-prefix", type=Path, default=None)
    parser.add_argument("--robot", default="manipulador")
    options = parser.parse_args(args)
    prefix = options.output_prefix or options.cartesian_csv.with_suffix("")
    prefix.parent.mkdir(parents=True, exist_ok=True)
    cartesian = read_csv(options.cartesian_csv)
    joint = read_csv(options.joint_csv)
    outputs = plot_cartesian(cartesian, prefix, options.robot)
    outputs.extend(plot_joints(joint, prefix, options.robot))
    for output in outputs:
        print(output)


if __name__ == "__main__":
    main()
