"""Genera una figura de fuerza, error y seguimiento XY a partir del CSV."""

import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", nargs="+", type=Path, help="Uno o varios registros CSV para comparar")
    parser.add_argument("--output", type=Path, default=None, help="Ruta de salida PNG")
    parser.add_argument("--phase", action="append", choices=("ESPERA", "APROXIMACION", "BUSQUEDA", "MANTENER", "TRAYECTORIA", "ERROR"),
                        help="Limitar el análisis a una fase; se puede repetir")
    parser.add_argument("--stride", type=int, default=1, help="Usar una de cada N muestras, por defecto 1")
    options = parser.parse_args(args)
    if options.stride < 1:
        raise SystemExit("--stride debe ser un entero positivo")
    runs = []
    for path in options.csv:
        with path.open(newline="", encoding="utf-8") as stream:
            rows = list(csv.DictReader(stream))
        if options.phase:
            phases = set(options.phase)
            rows = [row for row in rows if row["phase"] in phases]
        rows = rows[::options.stride]
        if not rows:
            raise SystemExit(f"El CSV {path} no contiene muestras para las fases solicitadas")
        runs.append((path, rows))
    figure, axes = plt.subplots(3, 1, figsize=(10, 9), constrained_layout=True)
    for path, rows in runs:
        raw_time = [float(row["time_s"]) for row in rows]
        time_s = [value - raw_time[0] for value in raw_time]
        label = f"{rows[0]['robot']} · {rows[0]['strategy']}"
        desired = [float(row["force_desired_n"]) for row in rows]
        measured = [float(row["force_measured_n"]) for row in rows]
        error = [float(row["force_error_n"]) for row in rows]
        x_ref, x = [float(row["x_ref_m"]) for row in rows], [float(row["x_m"]) for row in rows]
        y_ref, y = [float(row["y_ref_m"]) for row in rows], [float(row["y_m"]) for row in rows]
        axes[0].plot(time_s, desired, "--", alpha=0.65, label=f"{label} · deseada")
        axes[0].plot(time_s, measured, label=f"{label} · medida")
        axes[1].plot(time_s, error, label=label)
        axes[2].plot(x_ref, y_ref, "--", alpha=0.65, label=f"{label} · referencia")
        axes[2].plot(x, y, label=f"{label} · medida")
    axes[0].set_ylabel("Fuerza [N]")
    axes[0].legend()
    axes[0].grid(True, alpha=0.3)
    axes[1].set_ylabel("Error [N]")
    axes[1].legend()
    axes[1].grid(True, alpha=0.3)
    axes[2].set_xlabel("X [m]")
    axes[2].set_ylabel("Y [m]")
    axes[2].axis("equal")
    axes[2].legend()
    axes[2].grid(True, alpha=0.3)
    robots = {rows[0]["robot"] for _, rows in runs}
    title = "Control de fuerza" if len(runs) > 1 else f"Control de fuerza · {runs[0][1][0]['robot']} · {runs[0][1][0]['strategy']}"
    if len(runs) > 1 and len(robots) == 1:
        title += f" · {next(iter(robots))}"
    figure.suptitle(title)
    output = options.output or (options.csv[0].with_suffix(".png") if len(options.csv) == 1 else Path("comparacion-fuerza.png"))
    figure.savefig(output, dpi=160)
    print(output)


if __name__ == "__main__":
    main()
