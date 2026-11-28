#!/usr/bin/env python3
"""Aproxima el Jacobiano de Kinova Gen3 de 7 DoF mediante diferencias hacia delante.

La configuración q0 se evalúa en t0. Para calcular toda la matriz se repite el
ensayo desde q0 perturbando cada joint por separado hasta su q1 en t1. La
matriz es numérica porque este método requiere evaluar el MCD en configuraciones.
"""
from __future__ import annotations

import numpy as np
import sympy as sp

Q = sp.symbols("q1, q2, q3, q4, q5, q6, q7", real=True)
DH = [
    (0, -sp.Rational(2848, 10000), sp.pi/2, 0, "R", 1),
    (0, -sp.Rational(118, 10000), sp.pi/2, sp.pi, "R", 1),
    (0, -sp.Rational(4208, 10000), sp.pi/2, sp.pi, "R", 1),
    (0, -sp.Rational(128, 10000), sp.pi/2, sp.pi, "R", 1),
    (0, -sp.Rational(3143, 10000), sp.pi/2, sp.pi, "R", 1),
    (0, 0, sp.pi/2, sp.pi, "R", 1),
    (0, -sp.Rational(1674, 10000), sp.pi, sp.pi, "R", 1),
]
BASE = sp.Matrix([[1, 0, 0, 0], [0, -1, 0, 0], [0, 0, -1, 0], [0, 0, 0, 1]])
Q0 = np.array([0.2, -0.5, 0.6, 0.7, -0.4, 0.5, 0.3], dtype=float)
DELTA_Q = np.array([0.001, 0.001, 0.001, 0.001, 0.001, 0.001, 0.001], dtype=float)
T0 = 0.0
T1 = 0.1


def transformacion_dh(a, d, alpha, offset, kind, sign, qi):
    theta = offset + (qi if kind == "R" else 0)
    desplazamiento = d + (sign * qi if kind == "P" else 0)
    c, s = sp.cos(theta), sp.sin(theta)
    ca, sa = sp.cos(alpha), sp.sin(alpha)
    return sp.Matrix([
        [c, -s * ca, s * sa, a * c],
        [s, c * ca, -c * sa, a * s],
        [0, sa, ca, desplazamiento],
        [0, 0, 0, 1],
    ])


def cinematica_directa():
    T = BASE.copy()
    prefijos = []
    for i, row in enumerate(DH):
        prefijos.append(T.copy())
        T = T * transformacion_dh(*row, Q[i])
    return T, prefijos


T_SYMBOLIC, PREFIJOS_SYMBOLIC = cinematica_directa()
FK_NUMERICA = sp.lambdify(Q, [T_SYMBOLIC, *PREFIJOS_SYMBOLIC], modules="numpy")


def matrices(q):
    valores = FK_NUMERICA(*q)
    T = np.asarray(valores[0], dtype=float)
    prefijos = [np.asarray(value, dtype=float) for value in valores[1:]]
    return T, prefijos


def pose(q):
    T, _ = matrices(q)
    return T[:3, 3], T[:3, :3]


def jacobiano_geometrico(q):
    T, prefijos = matrices(q)
    p_e = T[:3, 3]
    J = np.zeros((6, len(Q)))
    for i, (row, T_0i) in enumerate(zip(DH, prefijos)):
        o_i = T_0i[:3, 3]
        z_i = T_0i[:3, 2]
        if row[4] == "R":
            J[:3, i] = np.cross(z_i, p_e - o_i)
            J[3:, i] = z_i
        else:
            J[:3, i] = row[5] * z_i
    return J


def vector_rotacion(R):
    """Logaritmo de una rotación como vector eje-ángulo, en el marco base."""
    cos_theta = np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0)
    theta = np.arccos(cos_theta)
    vee = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if theta < 1e-8:
        return 0.5 * vee
    return theta / (2.0 * np.sin(theta)) * vee


def jacobiano():
    dt = T1 - T0
    p0, R0 = pose(Q0)
    J = np.zeros((6, len(Q)))
    for i, dq in enumerate(DELTA_Q):
        q1 = Q0.copy()
        q1[i] += dq
        p1, R1 = pose(q1)
        qdot_i = dq / dt
        v_efector = (p1 - p0) / dt
        omega_efector = vector_rotacion(R1 @ R0.T) / dt
        J[:3, i] = v_efector / qdot_i
        J[3:, i] = omega_efector / qdot_i
    return J


def main():
    J = jacobiano()
    J_referencia = jacobiano_geometrico(Q0)
    error = np.abs(J - J_referencia)
    print("Kinova Gen3 de 7 DoF — Jacobiano geométrico aproximado, marco base")
    unidades = ["m" if row[4] == "P" else "rad" for row in DH]
    print(f"q0 = {Q0}, unidades por joint = {unidades}, t0 = {T0} s, t1 = {T1} s")
    print("Configuración q1 usada para cada columna:")
    for i, dq in enumerate(DELTA_Q):
        q1 = Q0.copy()
        q1[i] += dq
        print(f"  columna {i + 1}: {q1}")
    print("Filas: [vx, vy, vz, wx, wy, wz]; columnas: joints en orden DH1")
    print(f"Dimensión: {J.shape[0]} × {J.shape[1]}")
    print(np.array2string(J, precision=6, suppress_small=True, max_line_width=180))
    print(f"Error máximo frente al método geométrico en q0: {np.max(error):.3e}")


if __name__ == "__main__":
    main()
