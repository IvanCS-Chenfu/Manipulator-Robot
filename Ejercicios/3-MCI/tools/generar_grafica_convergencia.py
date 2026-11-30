#!/usr/bin/env python3
"""Genera la comparación de convergencia PINV/DLS para el UR5e de 3-MCI.

La iteración sigue la formulación de ``manipulator_mci.solvers.solve_iterative``:
error de pose en la base, ponderación angular, límite de incremento y búsqueda
lineal que solo acepta pasos que reducen el residuo ponderado.
"""

from __future__ import annotations

import csv
import sys
from dataclasses import dataclass
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

PACKAGE = Path(__file__).resolve().parents[1] / "Gazebo" / "src" / "manipulator_mci"
sys.path.insert(0, str(PACKAGE))

from manipulator_mci.kinematics import (  # noqa: E402
    direct_dh_fk,
    geometric_jacobian,
    get_model,
)
from manipulator_mci.solvers import pose_error, pose_from_xyz_rpy  # noqa: E402


ROOT = Path(__file__).resolve().parents[3]
FIGURES = ROOT / "Figuras" / "3-MCI"
PNG = FIGURES / "mci-convergencia-pinv-dls.png"
CSV = FIGURES / "mci-convergencia-pinv-dls.csv"

POSITION_TOLERANCE = 1e-4
ORIENTATION_TOLERANCE = 1e-3
ORIENTATION_SCALE = 0.25
DAMPING = 0.05
MAX_STEP = 0.25
MAX_ITERATIONS = 250


@dataclass(frozen=True)
class Case:
    key: str
    title: str
    target: np.ndarray
    seed: tuple[float, ...]


def cases(model) -> tuple[Case, ...]:
    names = model.joint_names
    ordinary_seed = (0.1, -0.4, 0.8, -0.4, 0.8, 0.3)
    capture_configuration = (0.2, -0.5, 0.8, -0.4, 0.6, 0.3)
    singular_configuration = (0.5, -0.8, 1.0, -0.2, 0.0, 0.8)

    def fk(configuration):
        return direct_dh_fk(model, dict(zip(names, configuration)))

    return (
        Case("alcanzable", "Objetivo alcanzable", fk(capture_configuration), ordinary_seed),
        Case(
            "incompatible",
            "Objetivo fuera del alcance",
            pose_from_xyz_rpy((2.0, 1.0, 1.0, 0.0, 0.0, 0.0)),
            ordinary_seed,
        ),
        Case(
            "singular",
            "Cerca de singularidad de muñeca",
            fk(singular_configuration),
            (0.2, -0.5, 0.8, -0.4, 0.001, 0.3),
        ),
    )


def solve_with_trace(model, target: np.ndarray, seed: tuple[float, ...], method: str):
    names = model.joint_names
    q = np.asarray(seed, dtype=float)
    weights = np.diag((1.0, 1.0, 1.0, ORIENTATION_SCALE,
                       ORIENTATION_SCALE, ORIENTATION_SCALE))
    history = []
    status = "max_iterations"

    for iteration in range(MAX_ITERATIONS + 1):
        state = dict(zip(names, q))
        current = direct_dh_fk(model, state)
        error, position_norm, orientation_norm = pose_error(target, current)
        jacobian = geometric_jacobian(model, state).matrix
        sigma_min = float(np.linalg.svd(weights @ jacobian, compute_uv=False)[-1])
        history.append((iteration, position_norm, orientation_norm, sigma_min))

        if (position_norm <= POSITION_TOLERANCE
                and orientation_norm <= ORIENTATION_TOLERANCE):
            status = "convergió"
            break
        if iteration == MAX_ITERATIONS:
            break

        weighted_jacobian = weights @ jacobian
        weighted_error = weights @ error
        if method == "pinv":
            delta = np.linalg.pinv(weighted_jacobian, rcond=1e-6) @ weighted_error
        else:
            delta = np.linalg.solve(
                weighted_jacobian.T @ weighted_jacobian
                + DAMPING**2 * np.eye(len(names)),
                weighted_jacobian.T @ weighted_error,
            )

        largest = float(np.max(np.abs(delta)))
        if largest > MAX_STEP:
            delta *= MAX_STEP / largest

        current_cost = float(np.linalg.norm(weighted_error))
        accepted = False
        line_search_scale = 1.0
        for _ in range(12):
            candidate = np.clip(q + line_search_scale * delta, -2 * np.pi, 2 * np.pi)
            candidate_state = dict(zip(names, candidate))
            candidate_pose = direct_dh_fk(model, candidate_state)
            candidate_error, _, _ = pose_error(target, candidate_pose)
            candidate_cost = float(np.linalg.norm(weights @ candidate_error))
            if candidate_cost < current_cost - 1e-12:
                q = candidate
                accepted = True
                break
            line_search_scale *= 0.5

        if not accepted:
            status = "paso estancado"
            break

    return history, status


def main() -> None:
    FIGURES.mkdir(parents=True, exist_ok=True)
    model = get_model("ur5e")
    scenarios = cases(model)
    results = {}
    rows = []

    for case in scenarios:
        for method in ("pinv", "dls"):
            history, status = solve_with_trace(model, case.target, case.seed, method)
            results[(case.key, method)] = (history, status)
            for iteration, position_error, orientation_error, sigma_min in history:
                rows.append({
                    "caso": case.key,
                    "metodo": method,
                    "iteracion": iteration,
                    "error_posicion_m": f"{position_error:.12g}",
                    "error_orientacion_rad": f"{orientation_error:.12g}",
                    "sigma_min_jacobiano_ponderado": f"{sigma_min:.12g}",
                    "estado_final": status,
                })

    with CSV.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)

    colors = {"pinv": "#2463A6", "dls": "#D17A00"}
    labels = {"pinv": "Pseudoinversa", "dls": "DLS"}
    fig, axes = plt.subplots(2, 3, figsize=(15.5, 8.2), sharex="col")
    fig.suptitle(
        "Convergencia de la MCI iterativa del UR5e",
        fontsize=17,
        fontweight="bold",
        y=0.99,
    )

    for column, case in enumerate(scenarios):
        sigma0 = results[(case.key, "pinv")][0][0][3]
        title = case.title
        if case.key == "singular":
            title += f"\n$\\sigma_{{min}}(WJ)_0={sigma0:.1e}$"
        axes[0, column].set_title(title, fontsize=11, pad=10)

        for method in ("pinv", "dls"):
            history, status = results[(case.key, method)]
            iterations = [sample[0] for sample in history]
            position = [max(sample[1], 1e-12) for sample in history]
            orientation = [max(sample[2], 1e-12) for sample in history]
            axes[0, column].plot(
                iterations, position, marker="o", markersize=2.7,
                linewidth=1.8, color=colors[method], label=labels[method],
            )
            axes[1, column].plot(
                iterations, orientation, marker="o", markersize=2.7,
                linewidth=1.8, color=colors[method], label=labels[method],
            )
            if case.key != "alcanzable":
                axes[0, column].text(
                    0.98, 0.04 if method == "pinv" else 0.13,
                    f"{labels[method]}: {status}",
                    transform=axes[0, column].transAxes,
                    ha="right", va="bottom", fontsize=8, color=colors[method],
                )

        for row, tolerance in ((0, POSITION_TOLERANCE),
                               (1, ORIENTATION_TOLERANCE)):
            axis = axes[row, column]
            axis.axhline(tolerance, color="#555555", linestyle="--", linewidth=1)
            axis.set_yscale("log")
            axis.grid(True, which="both", alpha=0.24)
            axis.set_xlabel("Iteración")

    axes[0, 0].set_ylabel("Error de posición (m)")
    axes[1, 0].set_ylabel("Error de orientación (rad)")
    handles, labels_in_legend = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels_in_legend, loc="upper center", ncol=2,
               bbox_to_anchor=(0.5, 0.955), frameon=False)
    fig.text(
        0.5, 0.015,
        "Mismo objetivo y semilla para ambos métodos en cada caso. "
        "Líneas discontinuas: tolerancias de posición y orientación. "
        "El caso incompatible supera el alcance geométrico del UR5e.",
        ha="center", fontsize=9,
    )
    fig.tight_layout(rect=(0.02, 0.055, 0.99, 0.91), h_pad=1.2, w_pad=1.2)
    fig.savefig(PNG, dpi=190, bbox_inches="tight")
    print(f"Figura: {PNG}")
    print(f"Datos:  {CSV}")
    for case in scenarios:
        for method in ("pinv", "dls"):
            history, status = results[(case.key, method)]
            last = history[-1]
            print(
                f"{case.key}/{method}: {status}, iteraciones={last[0]}, "
                f"error_p={last[1]:.6g} m, error_R={last[2]:.6g} rad, "
                f"sigma_min_inicial={history[0][3]:.6g}"
            )


if __name__ == "__main__":
    main()
