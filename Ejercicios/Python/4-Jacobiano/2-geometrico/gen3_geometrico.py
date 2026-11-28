#!/usr/bin/env python3
"""Calcula el Jacobiano de Kinova Gen3 de 7 DoF mediante 2 geometrico.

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


def jacobiano():
    T = BASE.copy()
    joints = []
    for i, row in enumerate(DH):
        # En DH1 el joint i gira o se traslada alrededor/a lo largo de z_(i-1).
        joints.append((T[:3, 3], T[:3, 2], row[4], row[5]))
        T = T * transformacion_dh(*row, Q[i])
    p_e = T[:3, 3]
    columns = []
    for o_i, z_i, kind, sign in joints:
        if kind == "R":
            columns.append(sp.Matrix.vstack(z_i.cross(p_e - o_i), z_i))
        else:
            columns.append(sp.Matrix.vstack(sign * z_i, sp.zeros(3, 1)))
    return sp.Matrix.hstack(*columns)


def main():
    J = jacobiano()
    print("Kinova Gen3 de 7 DoF — Jacobiano geométrico J(q), marco base")
    print("Filas: [vx, vy, vz, wx, wy, wz]; columnas: variables articulares en orden DH1")
    print(f"Dimensión: {J.rows} × {J.cols}")
    sp.pprint(J, wrap_line=False)


if __name__ == "__main__":
    main()
