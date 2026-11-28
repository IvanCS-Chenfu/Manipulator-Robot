#!/usr/bin/env python3
"""Calcula el Jacobiano de Kinova Gen3 de 7 DoF mediante 3 propagacion velocidades.

Las variables articulares se mantienen simbólicas. Se usa la tabla DH1 del MCD,
con las mismas longitudes, offsets, sentidos y marco final descritos en la wiki.
"""
from __future__ import annotations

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


def skew(v):
    return sp.Matrix([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def jacobiano():
    T = BASE.copy()
    joints = []
    for i, row in enumerate(DH):
        joints.append((T.copy(), row[4], row[5]))
        T = T * transformacion_dh(*row, Q[i])
    p_e = T[:3, 3]
    columns = []
    for T_0i, kind, sign in joints:
        R_0i = T_0i[:3, :3]
        o_i = T_0i[:3, 3]
        # Twist local en el orden [omega, v_origen].
        if kind == "R":
            S_i = sp.Matrix([0, 0, 1, 0, 0, 0])
        else:
            S_i = sp.Matrix([0, 0, 0, 0, 0, sign])
        Ad = sp.zeros(6)
        Ad[:3, :3] = R_0i
        Ad[3:, :3] = skew(o_i) * R_0i
        Ad[3:, 3:] = R_0i
        omega_v_origen = Ad * S_i
        omega = omega_v_origen[:3, :]
        v_origen = omega_v_origen[3:, :]
        v_efector = v_origen + omega.cross(p_e)
        columns.append(sp.Matrix.vstack(v_efector, omega))
    return sp.Matrix.hstack(*columns)


def main():
    J = jacobiano()
    print("Kinova Gen3 de 7 DoF — Jacobiano geométrico J(q), marco base")
    print("Filas: [vx, vy, vz, wx, wy, wz]; columnas: variables articulares en orden DH1")
    print(f"Dimensión: {J.rows} × {J.cols}")
    sp.pprint(J, wrap_line=False)


if __name__ == "__main__":
    main()
