"""Genera calculadoras CSV de MCI con fórmulas editables en hojas de cálculo."""

from __future__ import annotations

import csv
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT / "Figuras" / "3-MCI"
OUT.mkdir(parents=True, exist_ok=True)


def save(name: str, rows: list[list[object]]) -> None:
    with (OUT / name).open("w", encoding="utf-8-sig", newline="") as stream:
        csv.writer(stream, delimiter=";", quoting=csv.QUOTE_MINIMAL).writerows(rows)


def scara_geometric() -> None:
    yaw_error_trace = (
        "(COS(B19+C19+$B$13)*(COS($B$9)*COS($B$8)+SIN($B$9)*SIN($B$8)*SIN($B$7)+COS($B$9)*COS($B$7))"
        "+SIN(B19+C19+$B$13)*(SIN($B$9)*COS($B$8)-COS($B$9)*SIN($B$8)*SIN($B$7)+SIN($B$9)*COS($B$7))"
        "+COS($B$8)*COS($B$7)-1)/2"
    )
    rows = [
        ["Calculadora MCI — SCARA RRP — geométrico"],
        ["Edita x, y, z, roll, pitch, yaw; las dos ramas de codo se recalculan con el MCI geométrico."],
        ["Entrada", "Valor"],
        ["x (m)", "0.46053049700144255"],
        ["y (m)", "0.0"],
        ["z (m)", "-0.10"],
        ["roll (rad)", "0.0"],
        ["pitch (rad)", "0.0"],
        ["yaw (rad)", "-0.4"],
        ["l1 (m)", "0.250"],
        ["l2 (m)", "0.250"],
        ["z0 (m)", "0.0"],
        ["offset yaw (rad)", "0.0"],
        [],
        ["Matriz geométrica inversa — dominio de posición"],
        ["c2", "=((B4^2+B5^2-B10^2-B11^2)/(2*B10*B11))"],
        ["Prueba de alcance XY", '=IF(ABS(B16)<=1;"alcanzable";"fuera del alcance")'],
        [],
        ["Rama", "q1 (rad)", "q2 (rad)", "s3 (m)", "error posición (m)", "error orientación (rad)", "Pose completa"],
        ["q2 positivo", "=ATAN2(B4;B5)-ATAN2(B10+B11*COS(C19);B11*SIN(C19))", "=ACOS(MAX(-1;MIN(1;$B$16)))", "=$B$12-$B$6", "=SQRT((B4-(B10*COS(B19)+B11*COS(B19+C19)))^2+(B5-(B10*SIN(B19)+B11*SIN(B19+C19)))^2+(B6-($B$12-D19))^2)", f"=ACOS(MAX(-1;MIN(1;{yaw_error_trace.replace('B19+C19', 'B19+C19')})))", '=IF(OR(ABS($B$16)>1;E19>0.0001;F19>0.001);"no válida";"válida")'],
        ["q2 negativo", "=ATAN2(B4;B5)-ATAN2(B10+B11*COS(C20);B11*SIN(C20))", "=-ACOS(MAX(-1;MIN(1;$B$16)))", "=$B$12-$B$6", "=SQRT((B4-(B10*COS(B20)+B11*COS(B20+C20)))^2+(B5-(B10*SIN(B20)+B11*SIN(B20+C20)))^2+(B6-($B$12-D20))^2)", f"=ACOS(MAX(-1;MIN(1;{yaw_error_trace.replace('B19+C19', 'B20+C20')})))", '=IF(OR(ABS($B$16)>1;E20>0.0001;F20>0.001);"no válida";"válida")'],
        [],
        ["La orientación del SCARA exige roll=pitch=0 y yaw=q1+q2+offset. El ángulo de error usa el ángulo geodésico de la matriz de rotación."],
    ]
    save("mci-scara-geometrico.csv", rows)


def ur5e_analytic() -> None:
    rows: list[list[object]] = [
        ["Calculadora MCI — UR5e — analítico cerrado"],
        ["Edita la pose objetivo. Cada fila enumera una combinación de hombro, muñeca y codo; los límites se filtran después en ROS 2."],
        ["Entrada", "Valor"],
        ["x (m)", "0.7545353003"], ["y (m)", "0.3728383955"], ["z (m)", "0.1567653842"],
        ["roll (rad)", "1.5130399270"], ["pitch (rad)", "-0.2170275531"], ["yaw (rad)", "2.7563742859"],
        ["semilla q1 (rad)", "0.0"], ["semilla q5 (rad)", "0.0"], ["semilla q6 (rad)", "0.0"],
        [], ["R objetivo: Rz(yaw) Ry(pitch) Rx(roll)"],
    ]
    # Spreadsheet cells B4:B10 hold xyz/roll-pitch-yaw. Rows 13–21 are R.
    c = lambda r: f"$B${r}"
    roll, pitch, yaw = c(7), c(8), c(9)
    cy, sy, cp, sp, cr, sr = f"COS({yaw})", f"SIN({yaw})", f"COS({pitch})", f"SIN({pitch})", f"COS({roll})", f"SIN({roll})"
    R = [
        [f"={cy}*{cp}", f"={cy}*{sp}*{sr}-{sy}*{cr}", f"={cy}*{sp}*{cr}+{sy}*{sr}"],
        [f"={sy}*{cp}", f"={sy}*{sp}*{sr}+{cy}*{cr}", f"={sy}*{sp}*{cr}-{cy}*{sr}"],
        [f"=-{sp}", f"={cp}*{sr}", f"={cp}*{cr}"],
    ]
    rows += [["Fila", "R1", "R2", "R3"]]
    for i, row in enumerate(R, 13):
        rows.append([i - 12, *row])
    rows += [[], ["Transformación objetivo del marco analítico UR"], ["Entrada", "Fórmula"]]
    analytic_entries = {
        "T02": "=-D18", "T00": "=-B16", "T01": "=-C16", "T03": "=-B4",
        "T12": "=-D17", "T10": "=-B17", "T11": "=-C17", "T13": "=-B5",
        "T22": "=D18", "T20": "=B18", "T21": "=C18", "T23": "=B6",
    }
    refs = {}
    rownum = 0
    entry_start = len(rows) + 1
    for rownum, (name, formula) in enumerate(analytic_entries.items(), start=entry_start):
        rows.append([name, formula])
        refs[name] = f"$B${rownum}"
    # Geometric constants and the two analytic q1 branches.
    rows += [[], ["Intermedios del despeje", "Fórmula"]]
    consts = {"d1": 0.1625, "a2": -0.4250, "a3": -0.3922,
              "d4": 0.1333, "d5": 0.0997, "d6": 0.0996}
    const_ref = {}
    const_start = len(rows) + 1
    for rnum, (name, value) in enumerate(consts.items(), start=const_start):
        rows.append([name, value]); const_ref[name] = f"$B${rnum}"
    ab_start = len(rows) + 1
    a_ref, b_ref = f"$B${ab_start}", f"$B${ab_start+1}"
    q1plus_ref, q1minus_ref = f"$B${ab_start+2}", f"$B${ab_start+3}"
    rows += [["A", f"={const_ref['d6']}*{refs['T12']}-{refs['T13']}"],
             ["B", f"={const_ref['d6']}*{refs['T02']}-{refs['T03']}"],
             ["q1 rama +", f"=ATAN2({a_ref};-{b_ref})+ACOS(MAX(-1;MIN(1;{const_ref['d4']}/SQRT({a_ref}^2+{b_ref}^2))))"],
             ["q1 rama -", f"=ATAN2({a_ref};-{b_ref})-ACOS(MAX(-1;MIN(1;{const_ref['d4']}/SQRT({a_ref}^2+{b_ref}^2))))"],
             [], ["Ocho candidatas analíticas: dos ramas q1 × dos q5 × dos codos"],
             ["Rama", "hombro", "muñeca", "codo", "q1", "q5", "q6", "x04x", "x04y", "p13x", "p13y", "c3", "q3", "q2", "q4", "sin(q5) aux", "Dominio real"]]
    # Spreadsheet row references: A/B values at 40–43, constants in rows 39–44.
    # Recompute exact references from the generated row count before adding the
    # candidate table: this keeps formulas stable if the header is edited.
    d1, a2, a3, d4, d5, d6 = (const_ref[k] for k in ("d1", "a2", "a3", "d4", "d5", "d6"))
    col = lambda number: chr(ord("A") + number - 1)
    for shoulder in range(2):
        q1ref = q1plus_ref if shoulder == 0 else q1minus_ref
        for wrist in range(2):
            for elbow in range(2):
                rnum = len(rows) + 1
                at = lambda number: f"{col(number)}{rnum}"
                q5ratio = f"(({refs['T03']}*SIN({q1ref})-{refs['T13']}*COS({q1ref})-{d4})/{d6})"
                q5angle = f"ACOS(MAX(-1;MIN(1;{at(16)})) )"
                q5 = f"IF(C{rnum}=1;{q5angle};2*PI()-{q5angle})"
                q6 = (f"=IF(ABS(SIN({at(6)}))<1E-8;MOD({c(11)};2*PI());"
                      f"ATAN2(SIGN(SIN({at(6)}))*({refs['T00']}*SIN({at(5)})-{refs['T10']}*COS({at(5)}));"
                      f"-SIGN(SIN({at(6)}))*({refs['T01']}*SIN({at(5)})-{refs['T11']}*COS({at(5)}))))")
                x04x = (f"=(-SIN({at(6)})*({refs['T02']}*COS({at(5)})+{refs['T12']}*SIN({at(5)}))"
                        f"-COS({at(6)})*(SIN({at(7)})*({refs['T01']}*COS({at(5)})+{refs['T11']}*SIN({at(5)}))"
                        f"-COS({at(7)})*({refs['T00']}*COS({at(5)})+{refs['T10']}*SIN({at(5)}))))")
                x04y = (f"=COS({at(6)})*({refs['T20']}*COS({at(7)})-{refs['T21']}*SIN({at(7)}))"
                        f"-{refs['T22']}*SIN({at(6)})")
                p13x = (f"={d5}*(SIN({at(7)})*({refs['T00']}*COS({at(5)})+{refs['T10']}*SIN({at(5)}))"
                        f"+COS({at(7)})*({refs['T01']}*COS({at(5)})+{refs['T11']}*SIN({at(5)})))"
                        f"-{d6}*({refs['T02']}*COS({at(5)})+{refs['T12']}*SIN({at(5)}))"
                        f"+{refs['T03']}*COS({at(5)})+{refs['T13']}*SIN({at(5)})")
                p13y = (f"={refs['T23']}-{d1}-{d6}*{refs['T22']}+{d5}*"
                        f"({refs['T21']}*COS({at(7)})+{refs['T20']}*SIN({at(7)}))")
                c3 = f"=({at(10)}^2+{at(11)}^2-{a2}^2-{a3}^2)/(2*{a2}*{a3})"
                q3angle = f"ACOS(MAX(-1;MIN(1;{at(12)})))"
                q3 = f"IF(D{rnum}=1;{q3angle};2*PI()-{q3angle})"
                aa, bb = f"({a2}+{a3}*{at(12)})", f"({a3}*SIN({q3angle}))"
                den = f"({a2}^2+{a3}^2+2*{a2}*{a3}*{at(12)})"
                if elbow == 0:
                    q2 = f"=ATAN2(({aa}*{at(10)}+{bb}*{at(11)})/{den};({aa}*{at(11)}-{bb}*{at(10)})/{den})"
                else:
                    q2 = f"=ATAN2(({aa}*{at(10)}-{bb}*{at(11)})/{den};({aa}*{at(11)}+{bb}*{at(10)})/{den})"
                c23, s23 = f"COS({at(14)}+{at(13)})", f"SIN({at(14)}+{at(13)})"
                q4 = f"=ATAN2({at(8)}*{c23}+{at(9)}*{s23};{c23}*{at(9)}-{s23}*{at(8)})"
                shoulder_ratio = f"({d4}/SQRT({a_ref}^2+{b_ref}^2))"
                valid = f'=IF(OR(ABS({shoulder_ratio})>1;ABS({at(16)})>1;ABS({at(12)})>1);"no real";"real; comprueba límites y FK")'
                rows.append([f"H{shoulder+1}-W{wrist+1}-C{elbow+1}", shoulder+1, wrist+1, elbow+1,
                             f"={q1ref}", f"={q5}", q6, x04x, x04y, p13x, p13y, c3,
                             f"={q3}", q2, q4, f"={q5ratio}", valid])
    rows += [[], ["Nota", "El CSV enumera raíces algebraicas reales; el nodo valida límites y pose con la FK DH1 completa."],
             ["Selección", "branch_index selecciona por orden una candidata válida; si se omite, se elige la más cercana a la semilla."]]
    save("mci-ur5e-analitico.csv", rows)


def gen3_wrist_center() -> None:
    """Calcula el centro de muñeca objetivo con la pose editable del Gen3."""
    rows: list[list[object]] = [
        ["Calculadora MCI — Kinova Gen3 — centro de muñeca para desacoplo"],
        ["Edita la pose objetivo: las fórmulas calculan Rz(yaw)Ry(pitch)Rx(roll) y restan R por el offset herramienta-centro."],
        ["Entrada", "Valor"],
        ["x (m)", "0.588792"], ["y (m)", "0.117596"], ["z (m)", "0.759367"],
        ["roll (rad)", "-0.430356"], ["pitch (rad)", "0.786087"], ["yaw (rad)", "-0.018145"],
        [], ["Orientación objetivo R = Rz(yaw) Ry(pitch) Rx(roll)"], ["Fila", "R1", "R2", "R3"],
    ]
    c = lambda r: f"$B${r}"
    roll, pitch, yaw = c(7), c(8), c(9)
    cy, sy, cp, sp, cr, sr = (f"COS({yaw})", f"SIN({yaw})", f"COS({pitch})", f"SIN({pitch})",
                               f"COS({roll})", f"SIN({roll})")
    rot = [
        [f"={cy}*{cp}", f"={cy}*{sp}*{sr}-{sy}*{cr}", f"={cy}*{sp}*{cr}+{sy}*{sr}"],
        [f"={sy}*{cp}", f"={sy}*{sp}*{sr}+{cy}*{cr}", f"={sy}*{sp}*{cr}-{cy}*{sr}"],
        [f"=-{sp}", f"={cp}*{sr}", f"={cp}*{cr}"],
    ]
    for r, values in enumerate(rot, start=13):
        rows.append([r - 12, *values])
    rows += [[], ["Centro de muñeca W* = p* - R* r_tool->W"], ["Componente", "Valor (m)"],
             ["Offset herramienta-centro en marco herramienta X", 0.0000348157178],
             ["Offset herramienta-centro en marco herramienta Y", -0.000171751328],
             ["Offset herramienta-centro en marco herramienta Z", 0.167455],
             ["W*x (m)", "=B4-(B13*B19+C13*B20+D13*B21)"],
             ["W*y (m)", "=B5-(B14*B19+C14*B20+D14*B21)"],
             ["W*z (m)", "=B6-(B15*B19+C15*B20+D15*B21)"], [],
             ["Alcance", "Este CSV calcula el subproblema geométrico de posición del desacoplo. El paquete continúa iterativamente la búsqueda de la postura de brazo y luego resuelve la muñeca; la candidata se valida con la FK DH1 completa."],
             ["Tolerancia de concurrencia usada", "0.0002 m; la cadena local tiene aproximadamente 0.000175 m de falta de concurrencia."],
    ]
    save("mci-gen3-centro-muneca.csv", rows)


if __name__ == "__main__":
    scara_geometric()
    ur5e_analytic()
    gen3_wrist_center()
