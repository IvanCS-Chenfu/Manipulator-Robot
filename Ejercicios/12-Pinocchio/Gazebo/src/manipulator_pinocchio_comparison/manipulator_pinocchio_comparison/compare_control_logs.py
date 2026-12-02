"""Resume y representa dos ejecuciones del controlador con backends distintos."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import numpy as np


def _read_log(path: Path) -> tuple[list[dict[str, str]], list[str]]:
    with path.expanduser().resolve().open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        rows = list(reader)
        fields = list(reader.fieldnames or [])
    required = {"time_wall_s", "mode", "dynamics_backend", "inverse_dynamics_ms",
                "inverse_dynamics_cpu_ms"}
    missing = required - set(fields)
    if missing:
        raise ValueError(f"{path}: faltan columnas {sorted(missing)}")
    joints = [field.removeprefix("error:") for field in fields
              if field.startswith("error:")]
    if not joints or any(f"tau_gazebo:{joint}" not in fields for joint in joints):
        raise ValueError(f"{path}: no contiene error y torque para todos los joints")
    return rows, joints


def _percentiles(values: np.ndarray) -> tuple[float, float, float, float]:
    return (float(np.mean(values)), float(np.median(values)),
            float(np.percentile(values, 95)), float(np.max(values)))


def _summarize(path: Path, expected_backend: str):
    rows, joints = _read_log(path)
    backends = {row["dynamics_backend"] for row in rows}
    if backends != {expected_backend}:
        raise ValueError(f"{path}: se esperaba backend {expected_backend}, aparece {backends}")
    tracking = [row for row in rows if row["mode"] == "seguimiento"]
    holding = [row for row in rows if row["mode"] == "sostén"]
    if not tracking:
        raise ValueError(f"{path}: no hay muestras de seguimiento")
    errors = np.asarray([[float(row[f"error:{joint}"]) for joint in joints]
                         for row in tracking])
    torques = np.asarray([[float(row[f"tau_gazebo:{joint}"]) for joint in joints]
                          for row in tracking])
    wall_ms = np.asarray([float(row["inverse_dynamics_ms"]) for row in tracking])
    cpu_ms = np.asarray([float(row["inverse_dynamics_cpu_ms"]) for row in tracking])
    elapsed = np.asarray([float(row["time_wall_s"]) for row in tracking])
    elapsed -= elapsed[0]
    saturation_fields = [field for field in rows[0] if field.startswith("saturated:")]
    saturations = sum(float(row[field]) > 0.5 for row in rows for field in saturation_fields)
    final_error_norm = (float(np.linalg.norm([float(holding[-1][f"error:{joint}"])
                                             for joint in joints]))
                        if holding else float("nan"))
    return {
        "backend": expected_backend,
        "log_file": path.name,
        "tracking_samples": len(tracking),
        "hold_samples": len(holding),
        "tracking_error_rmse": float(np.sqrt(np.mean(errors ** 2))),
        "tracking_error_max_abs": float(np.max(np.abs(errors))),
        "final_hold_error_norm": final_error_norm,
        "applied_torque_rms": float(np.sqrt(np.mean(torques ** 2))),
        "applied_torque_max_abs": float(np.max(np.abs(torques))),
        "inverse_dynamics_wall_mean_ms": _percentiles(wall_ms)[0],
        "inverse_dynamics_wall_p50_ms": _percentiles(wall_ms)[1],
        "inverse_dynamics_wall_p95_ms": _percentiles(wall_ms)[2],
        "inverse_dynamics_wall_max_ms": _percentiles(wall_ms)[3],
        "inverse_dynamics_cpu_mean_ms": _percentiles(cpu_ms)[0],
        "inverse_dynamics_cpu_p50_ms": _percentiles(cpu_ms)[1],
        "inverse_dynamics_cpu_p95_ms": _percentiles(cpu_ms)[2],
        "inverse_dynamics_cpu_max_ms": _percentiles(cpu_ms)[3],
        "saturated_joint_samples": saturations,
        "elapsed_s": float(elapsed[-1]),
        "elapsed": elapsed,
        "error_norm": np.linalg.norm(errors, axis=1),
        "torque_norm": np.linalg.norm(torques, axis=1),
        "wall_ms": wall_ms,
    }


def main(args=None) -> None:
    parser = argparse.ArgumentParser(
        description="Compara registros CSV del controlador propio y Pinocchio.")
    parser.add_argument("own_log", type=Path, help="CSV generado con backend own")
    parser.add_argument("pinocchio_log", type=Path,
                        help="CSV generado con backend pinocchio")
    parser.add_argument("--output-prefix", type=Path, required=True,
                        help="Prefijo de salida para la figura PNG y el resumen CSV")
    options = parser.parse_args(args)
    own = _summarize(options.own_log, "own")
    pinocchio = _summarize(options.pinocchio_log, "pinocchio")

    prefix = options.output_prefix.expanduser().resolve()
    prefix.parent.mkdir(parents=True, exist_ok=True)
    summary_path = prefix.with_name(prefix.name + "_resumen.csv")
    summary_fields = [key for key, value in own.items() if not isinstance(value, np.ndarray)]
    with summary_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=summary_fields)
        writer.writeheader()
        for result in (own, pinocchio):
            writer.writerow({key: result[key] for key in summary_fields})

    import matplotlib.pyplot as plt

    figure, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True, constrained_layout=True)
    for result, label in ((own, "Modelo propio"), (pinocchio, "Pinocchio")):
        axes[0].plot(result["elapsed"], result["error_norm"], label=label, linewidth=1.2)
        axes[1].plot(result["elapsed"], result["torque_norm"], label=label, linewidth=1.2)
        axes[2].plot(result["elapsed"], result["wall_ms"], label=label,
                     linewidth=0.8, alpha=0.45)
        window = min(21, len(result["wall_ms"]))
        if window > 1:
            smooth = np.convolve(result["wall_ms"], np.ones(window) / window, mode="valid")
            axes[2].plot(result["elapsed"][window - 1:], smooth,
                         linewidth=1.5, label=f"{label}, media móvil")
    axes[0].set_ylabel("Norma del error\narticular")
    axes[1].set_ylabel("Norma del torque\naplicado (N·m)")
    axes[2].set_ylabel("RNEA (ms)")
    axes[2].set_xlabel("Tiempo desde el inicio del seguimiento (s)")
    for axis in axes:
        axis.grid(True, alpha=0.25)
        axis.legend()
    figure.suptitle("UR5e: misma ley computed-torque, distinto backend")
    figure.savefig(prefix.with_name(prefix.name + ".png"), dpi=180)
    plt.close(figure)
    print(f"Figura: {prefix.with_name(prefix.name + '.png')}")
    print(f"Resumen: {summary_path}")


if __name__ == "__main__":
    main()
