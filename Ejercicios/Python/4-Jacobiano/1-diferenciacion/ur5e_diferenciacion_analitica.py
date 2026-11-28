#!/usr/bin/env python3
"""Calcula el Jacobiano de UR5e mediante 1 diferenciacion.

Las variables articulares se mantienen simbólicas. Se usa la tabla DH1 del MCD,
con las mismas longitudes, offsets, sentidos y marco final descritos en la wiki.
"""
from __future__ import annotations

import sympy as sp

Q = sp.symbols("q1, q2, q3, q4, q5, q6", real=True)
DH = [
    (0, sp.Rational(1625, 10000), sp.pi/2, 0, "R", 1),
    (sp.Rational(-4250, 10000), 0, 0, 0, "R", 1),
    (sp.Rational(-3922, 10000), 0, 0, 0, "R", 1),
    (0, sp.Rational(1333, 10000), sp.pi/2, 0, "R", 1),
    (0, sp.Rational(997, 10000), -sp.pi/2, 0, "R", 1),
    (0, sp.Rational(996, 10000), 0, 0, "R", 1),
]
BASE = sp.eye(4)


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
    T, prefijos = cinematica_directa()
    p = T[:3, 3]
    Jv = p.jacobian(Q)
    Jw = sp.zeros(3, len(Q))
    for i, row in enumerate(DH):
        if row[4] == "R":
            A_i = transformacion_dh(*row, Q[i])
            R_pre = prefijos[i][:3, :3]
            R_i = A_i[:3, :3]
            # Producto de la regla de la cadena: las rotaciones posteriores
            # se cancelan con R.T y queda R_pre*(dRi/dqi*Ri.T)*R_pre.T.
            S_local = R_i.diff(Q[i]) * R_i.T
            S_base = R_pre * S_local * R_pre.T
            Jw[:, i] = sp.Matrix([S_base[2, 1], S_base[0, 2], S_base[1, 0]])
    return sp.Matrix.vstack(Jv, Jw)


def main():
    J = jacobiano()
    print("UR5e — Jacobiano geométrico J(q), marco base")
    print("Filas: [vx, vy, vz, wx, wy, wz]; columnas: variables articulares en orden DH1")
    print(f"Dimensión: {J.rows} × {J.cols}")
    sp.pprint(J, wrap_line=False)


if __name__ == "__main__":
    main()
