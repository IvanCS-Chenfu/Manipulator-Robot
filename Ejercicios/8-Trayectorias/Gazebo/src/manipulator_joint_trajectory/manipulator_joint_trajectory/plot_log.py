"""Representa posición deseada/medida, error articular y esfuerzo aplicado."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt


def load_log(path: Path) -> tuple[list[float], list[str], dict[str, list[float]]]:
    with path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        if not reader.fieldnames or "time_wall_s" not in reader.fieldnames:
            raise ValueError(f"El archivo no contiene la cabecera esperada: {path}")
        rows = list(reader)
    if not rows:
        raise ValueError(f"El registro está vacío: {path}")
    series = {name: [float(row[name]) for row in rows] for name in reader.fieldnames
              if name != "mode"}
    joints = [column.split(":", 1)[1] for column in series if column.startswith("q_ref:")]
    if not joints:
        raise ValueError("El registro no contiene columnas q_ref:<joint>")
    start = series["time_wall_s"][0]
    times = [value - start for value in series["time_wall_s"]]
    return times, joints, series


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log_file", type=Path, help="CSV generado por joint_torque_controller")
    parser.add_argument("--output-prefix", type=Path, default=None,
                        help="Prefijo de salida; por defecto se usa el nombre del CSV")
    options = parser.parse_args(args)
    log_path = options.log_file.expanduser().resolve()
    prefix = (options.output_prefix.expanduser().resolve() if options.output_prefix else
              log_path.with_suffix(""))
    prefix.parent.mkdir(parents=True, exist_ok=True)
    times, joints, data = load_log(log_path)

    figure, axes = plt.subplots(len(joints), 1, figsize=(11, max(3.2, 2.8 * len(joints))),
                                sharex=True, squeeze=False)
    for axis, name in zip(axes[:, 0], joints):
        axis.plot(times, data[f"q_ref:{name}"], label="Deseada", linewidth=1.6)
        axis.plot(times, data[f"q:{name}"], label="Medida", linewidth=1.2, alpha=0.85)
        axis.set_ylabel(name)
        axis.grid(True, alpha=0.3)
    axes[0, 0].legend(loc="best")
    axes[-1, 0].set_xlabel("Tiempo desde el inicio del registro (s)")
    figure.suptitle("Seguimiento articular: referencia y estado medido")
    figure.tight_layout()
    position_path = prefix.parent / f"{prefix.name}_posicion.png"
    figure.savefig(position_path, dpi=160)
    plt.close(figure)

    figure, axes = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
    for name in joints:
        axes[0].plot(times, data[f"error:{name}"], label=name)
        axes[1].plot(times, data[f"tau_gazebo:{name}"], label=name)
    axes[0].set_ylabel("Error articular (rad o m)")
    axes[0].set_title("Error de seguimiento")
    axes[1].set_ylabel("Esfuerzo aplicado (N·m o N)")
    axes[1].set_xlabel("Tiempo desde el inicio del registro (s)")
    for axis in axes:
        axis.grid(True, alpha=0.3)
        axis.legend(loc="best", ncol=min(4, len(joints)))
    figure.suptitle("Seguimiento articular: error y esfuerzo")
    figure.tight_layout()
    error_path = prefix.parent / f"{prefix.name}_error_esfuerzo.png"
    figure.savefig(error_path, dpi=160)
    plt.close(figure)
    print(f"Gráficas guardadas en:\n{position_path}\n{error_path}")
