"""Genera calculadoras CSV de MCI con fórmulas editables en hojas de cálculo."""

from __future__ import annotations

import csv
from pathlib import Path
import sys

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT / "Figuras" / "3-MCI"
OUT.mkdir(parents=True, exist_ok=True)
MODEL_SRC = ROOT / "Ejercicios" / "3-MCI" / "Gazebo" / "src" / "manipulator_mci"
sys.path.insert(0, str(MODEL_SRC))
from manipulator_mci.kinematics import get_model
from manipulator_mci.solvers import (
    _joint_axes,
    _least_squares_axis_intersection,
    _rotation_vector,
    pose_error,
    pose_from_xyz_rpy,
)


def save(name: str, rows: list[list[object]]) -> None:
    with (OUT / name).open("w", encoding="utf-8-sig", newline="") as stream:
        csv.writer(stream, delimiter=";", quoting=csv.QUOTE_MINIMAL, lineterminator="\n").writerows(rows)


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


def iterative_calculator(robot: str, method: str, config_name: str, iterations: int = 8) -> None:
    """Exporta actualizaciones iterativas con FK, error y Jacobiano recalculables."""
    config_path = MODEL_SRC / "config" / config_name
    config = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    model = get_model(robot)
    names = model.joint_names
    target = config["target_pose"]
    seed = config["seed"]
    q0 = [float(seed[name]) for name in names]
    n = len(names)
    rows: list[list[object]] = [
        [f"Calculadora MCI iterativa — {robot} — {method.upper()}"],
        ["Edita la pose objetivo para recalcular cada FK, error, Jacobiano y actualización. Angulares ponderadas por orientation_scale."],
        ["Entrada", "Valor"],
        ["x (m)", target[0]], ["y (m)", target[1]], ["z (m)", target[2]],
        ["roll (rad)", target[3]], ["pitch (rad)", target[4]], ["yaw (rad)", target[5]],
        ["orientation_scale", float(config.get("orientation_scale", .25))],
        ["damping λ", float(config.get("damping", .05))],
        ["max_step", float(config.get("max_step", .25))],
        ["q inicial (rad/m)", *q0],
        ["Nombres en orden articular", *names],
        [],
        ["R objetivo = Rz(yaw) Ry(pitch) Rx(roll)"],
        ["fila", "columna 1", "columna 2", "columna 3"],
    ]

    def col(number: int) -> str:
        out = ""
        while number:
            number, remainder = divmod(number - 1, 26)
            out = chr(65 + remainder) + out
        return out

    def cell(row: int, column: int) -> str:
        return f"${col(column)}${row}"

    def add_matrix(label: str, values: list[list[object]]) -> int:
        width = max((len(row) for row in values), default=1)
        rows.append([label, *[f"c{i+1}" for i in range(width)]])
        first = len(rows) + 1
        for index, values_row in enumerate(values, 1):
            rows.append([index, *values_row])
        return first

    def add_vector(label: str, values: list[object]) -> int:
        rows.append([label])
        first = len(rows) + 1
        for index, value in enumerate(values, 1):
            rows.append([index, value])
        return first

    rr, pp, yy = "$B$7", "$B$8", "$B$9"
    cy, sy, cp, sp, cr, sr = (f"COS({yy})", f"SIN({yy})", f"COS({pp})", f"SIN({pp})",
                               f"COS({rr})", f"SIN({rr})")
    r_target = [
        [f"={cy}*{cp}", f"={cy}*{sp}*{sr}-{sy}*{cr}", f"={cy}*{sp}*{cr}+{sy}*{sr}"],
        [f"={sy}*{cp}", f"={sy}*{sp}*{sr}+{cy}*{cr}", f"={sy}*{sp}*{cr}-{cy}*{sr}"],
        [f"=-{sp}", f"={cp}*{sr}", f"={cp}*{cr}"],
    ]
    r_target_start = add_matrix("R*", r_target)
    state_row = 13

    def matrix_product(label: str, left: int, right: int) -> int:
        product = []
        for i in range(4):
            out_row = []
            for j in range(4):
                terms = [f"{cell(left+i, 2+k)}*{cell(right+k, 2+j)}" for k in range(4)]
                out_row.append("=" + "+".join(terms))
            product.append(out_row)
        return add_matrix(label, product)

    def constant_matrix(label: str, matrix: np.ndarray) -> int:
        return add_matrix(label, [[float(value) for value in row] for row in matrix])

    for iteration in range(1, iterations + 1):
        q_refs = [cell(state_row, 2+i) for i in range(n)]
        rows += [[], [f"ITERACIÓN {iteration}"], ["q_k (orden igual a la lista de entrada)", *[f"={ref}" for ref in q_refs]]]
        q_row = len(rows)
        prefix_rows: list[int] = []
        current = constant_matrix(f"T base — iteración {iteration}", model.base)
        for joint_index, (joint, q_ref) in enumerate(zip(model.rows, q_refs), 1):
            prefix_rows.append(current)
            angle = (f"({q_ref}+({joint.theta_offset:.16g}))" if joint.kind != "prismatic"
                     else f"({joint.theta_offset:.16g})")
            distance = (f"({joint.d:.16g}+({joint.q_sign:.16g})*{q_ref})" if joint.kind == "prismatic"
                        else f"({joint.d:.16g})")
            ct, st = f"COS({angle})", f"SIN({angle})"
            ca, sa = f"COS({joint.alpha:.16g})", f"SIN({joint.alpha:.16g})"
            a = joint.a
            a_mat = [
                [f"={ct}", f"=-{st}*{ca}", f"={st}*{sa}", f"={a:.16g}*{ct}"],
                [f"={st}", f"={ct}*{ca}", f"=-{ct}*{sa}", f"={a:.16g}*{st}"],
                ["=0", f"={sa}", f"={ca}", f"={distance}"],
                ["=0", "=0", "=0", "=1"],
            ]
            a_start = add_matrix(f"A{joint_index} DH1", a_mat)
            current = matrix_product(f"T0{joint_index}", current, a_start)
        tool_start = constant_matrix(f"T herramienta — iteración {iteration}", model.tool)
        final = matrix_product(f"T efector — iteración {iteration}", current, tool_start)

        q_error = []
        for i in range(3):
            for j in range(3):
                terms = [f"{cell(r_target_start+i, 2+k)}*{cell(final+j, 2+k)}" for k in range(3)]
                q_error.append("=" + "+".join(terms))
        q_error_start = add_matrix("Q=R*R_k^T", [q_error[0:3], q_error[3:6], q_error[6:9]])
        trace = "+".join(cell(q_error_start+i, 2+i) for i in range(3))
        theta_start = add_vector("Ángulo geodésico θ (rad)", [f"=ACOS(MAX(-1;MIN(1;({trace}-1)/2)))"])
        theta_ref = cell(theta_start, 2)
        factor_start = add_vector("Factor eje-ángulo", [f"=IF(ABS({theta_ref})<1E-7;0.5;{theta_ref}/(2*SIN({theta_ref})))"])
        factor_ref = cell(factor_start, 2)
        orient_pairs = [(2, 3), (3, 1), (1, 2)]
        orient_error = [f"={factor_ref}*({cell(q_error_start+b-1, 2+a-1)}-{cell(q_error_start+a-1, 2+b-1)})"
                        for a, b in orient_pairs]
        error_values = [
            f"=$B$4-{cell(final+i, 5)}" for i in range(3)
        ] + orient_error
        e_start = add_vector("e(q)=[p*-p; Log(R*R_k^T)]", error_values)

        # Geometric Jacobian for the same endpoint and base frame as the error.
        jacobian = []
        for component in range(6):
            out_row = []
            for joint, prefix in zip(model.rows, prefix_rows):
                ox, oy, oz = (cell(prefix+i, 5) for i in range(3))
                zx, zy, zz = (cell(prefix+i, 4) for i in range(3))
                px, py, pz = (cell(final+i, 5) for i in range(3))
                if joint.kind == "prismatic":
                    value = [f"=({joint.q_sign:.16g})*{zx}", f"=({joint.q_sign:.16g})*{zy}", f"=({joint.q_sign:.16g})*{zz}", "=0", "=0", "=0"][component]
                else:
                    value = [f"={zy}*({pz}-{oz})-{zz}*({py}-{oy})",
                             f"={zz}*({px}-{ox})-{zx}*({pz}-{oz})",
                             f"={zx}*({py}-{oy})-{zy}*({px}-{ox})",
                             f"={zx}", f"={zy}", f"={zz}"][component]
                if component >= 3:
                    value = f"={cell(10, 2)}*({value[1:]})"
                out_row.append(value)
            jacobian.append(out_row)
        j_start = add_matrix("J ponderado por orientación", jacobian)
        e_weighted = [f"={cell(e_start+i, 2)}" if i < 3 else f"={cell(10, 2)}*{cell(e_start+i, 2)}" for i in range(6)]
        ew_start = add_vector("e ponderado", e_weighted)

        # Pseudoinversa de rango completo usando ecuaciones normales; para 7 DoF
        # se usa la forma de espacio de tarea Jᵀ(JJᵀ)⁻¹e.
        if method == "pinv" and n == 7:
            gram = [["=" + "+".join(f"{cell(j_start+i, 2+k)}*{cell(j_start+j, 2+k)}" for k in range(n))
                     for j in range(6)] for i in range(6)]
            gram_start = add_matrix("G=J Jᵀ", gram)
            inv_apply = f"MMULT(MINVERSE($B${gram_start}:$G${gram_start+5});$B${ew_start}:$B${ew_start+5})"
            delta_formulas = [f"=INDEX(MMULT(TRANSPOSE($B${j_start}:$H${j_start+5});{inv_apply});{i+1};1)" for i in range(n)]
        else:
            gram = []
            for i in range(n):
                row = []
                for j in range(n):
                    products = "+".join(f"{cell(j_start+k, 2+i)}*{cell(j_start+k, 2+j)}" for k in range(6))
                    regularizer = (f"+$B$11^2" if method == "dls" and i == j else "")
                    row.append(f"=({products}{regularizer})")
                gram.append(row)
            gram_start = add_matrix("H=JᵀJ+λ²I" if method == "dls" else "H=JᵀJ", gram)
            b_values = ["=" + "+".join(f"{cell(j_start+k, 2+i)}*{cell(ew_start+k, 2)}" for k in range(6)) for i in range(n)]
            b_start = add_vector("Jᵀe ponderado", b_values)
            inv_apply = f"MMULT(MINVERSE($B${gram_start}:${col(n+1)}${gram_start+n-1});$B${b_start}:$B${b_start+n-1})"
            delta_formulas = [f"=INDEX({inv_apply};{i+1};1)" for i in range(n)]
        delta_start = len(rows) + 1
        rows.append(["Δq sin escala"] + delta_formulas)
        delta_refs = [cell(delta_start, 2+i) for i in range(n)]
        max_delta = ";".join("ABS("+ref+")" for ref in delta_refs)
        scale = f"=IF(MAX({max_delta})<1E-12;1;MIN(1;$B$12/MAX({max_delta})))"
        scale_start = add_vector("Escala del paso (max_step)", [scale])
        scale_ref = cell(scale_start, 2)
        qnext_formulas = [f"={q_refs[i]}+{scale_ref}*{delta_refs[i]}" for i in range(n)]
        next_row = len(rows) + 1
        rows.append(["q_(k+1)", *qnext_formulas])
        state_row = next_row
    rows += [[], ["Notas de uso"],
             ["Paso mostrado", "Las fórmulas presentan 8 actualizaciones del método local. Editar x,y,z,roll,pitch,yaw actualiza la secuencia; ampliar iteraciones requiere duplicar el último bloque usando q_(k+1) como nueva entrada."],
             ["Pseudoinversa", "Se expresa mediante ecuaciones normales cuando J tiene rango completo; para Gen3 redundante se usa Jᵀ(JJᵀ)⁻¹. Cerca de singularidades, la inversión directa puede estar mal condicionada; compara con DLS."],
             ["Alcance", "Este CSV educativo no aplica cotas articulares ni búsqueda lineal. El nodo ROS 2 sí evalúa límites, reduce el paso cuando hace falta y vuelve a medir la pose con FK DH1."],
             ["Método", "DLS resuelve (JᵀJ+λ²I)Δq=Jᵀe; la regularización λ se edita en la entrada. La matriz y el error usan el mismo marco base y orientación eje-ángulo."],
    ]
    robot_slug = {"scara_rrp": "scara", "ur5e": "ur5e", "kinova_gen3": "gen3"}[robot]
    filename = f"mci-{robot_slug}-{method}-iterativo.csv"
    save(filename, rows)


def gen3_decoupling_trace(config_name: str = "mci_gen3.yaml",
                          seed_config_name: str = "mci_gen3_dls.yaml") -> None:
    """Exporta el registro numérico completo de las dos etapas del desacoplo Gen3."""
    from math import pi

    config = yaml.safe_load((MODEL_SRC / "config" / config_name).read_text(encoding="utf-8"))
    model = get_model("kinova_gen3")
    names = model.joint_names
    seed_config = yaml.safe_load((MODEL_SRC / "config" / seed_config_name).read_text(encoding="utf-8"))
    q = np.array([float(seed_config["seed"][name]) for name in names])
    target = pose_from_xyz_rpy(config["target_pose"])
    damping = float(config.get("damping", 0.05))
    max_step = float(config.get("max_step", 0.25))
    max_iterations = int(config.get("max_iterations", 250))
    position_tolerance = float(config.get("position_tolerance", 1e-4))
    orientation_tolerance = float(config.get("orientation_tolerance", 1e-3))
    concurrency_tolerance = float(config.get("concurrency_tolerance", 1e-5))
    specs = {vertex.joint.name: vertex.joint for vertex in model.vertices}
    lower = np.array([specs[name].lower if specs[name].lower is not None else -np.inf for name in names])
    upper = np.array([specs[name].upper if specs[name].upper is not None else np.inf for name in names])
    rows: list[list[object]] = [
        ["Registro completo del MCI desacoplado — Kinova Gen3"],
        ["Traza numérica reproducible: pose y tolerancias de mci_gen3.yaml; semilla alternativa de mci_gen3_dls.yaml para mostrar las iteraciones no triviales."],
        ["Configuración", "Valor"],
        ["config de pose y tolerancias", config_name], ["config de semilla inicial", seed_config_name],
        ["robot", "kinova_gen3"], ["method", "decoupled"],
        ["x objetivo (m)", float(config["target_pose"][0])], ["y objetivo (m)", float(config["target_pose"][1])],
        ["z objetivo (m)", float(config["target_pose"][2])], ["roll objetivo (rad)", float(config["target_pose"][3])],
        ["pitch objetivo (rad)", float(config["target_pose"][4])], ["yaw objetivo (rad)", float(config["target_pose"][5])],
        ["damping λ", damping], ["max_step", max_step], ["tolerancia posición (m)", position_tolerance],
        ["tolerancia orientación (rad)", orientation_tolerance], ["tolerancia concurrencia (m)", concurrency_tolerance],
        [], ["Etapa", "Iteración", "Magnitud", "Fila", "Columna", "Valor", "Unidad", "Detalle"],
    ]

    def record(stage: str, iteration: int | str, name: str, value: object,
               unit: str = "", detail: str = "", row: int = "", column: int = "") -> None:
        rows.append([stage, iteration, name, row, column, value, unit, detail])

    def record_vector(stage: str, iteration: int | str, name: str, values: np.ndarray,
                      unit: str, labels: tuple[str, ...]) -> None:
        for label, value in zip(labels, np.asarray(values).ravel()):
            record(stage, iteration, name, float(value), unit, row=label)

    def record_matrix(stage: str, iteration: int, name: str, values: np.ndarray,
                      unit: str) -> None:
        for i in range(values.shape[0]):
            for j in range(values.shape[1]):
                record(stage, iteration, name, float(values[i, j]), unit, row=i + 1, column=j + 1)

    joint_labels = tuple(names)
    xyz_labels = ("x", "y", "z")
    rot_labels = ("rx", "ry", "rz")
    seed_state = dict(zip(names, q))
    seed_axes = _joint_axes(model, seed_state)
    center, concurrency_error = _least_squares_axis_intersection([seed_axes[name] for name in names[-3:]])
    if concurrency_error > concurrency_tolerance:
        raise ValueError(f"Concurrencia fuera de tolerancia: {concurrency_error:.6g} m")
    seed_pose = model.fk(seed_state)
    wrist_offset = seed_pose[:3, :3].T @ (seed_pose[:3, 3] - center)
    target_center = target[:3, 3] - target[:3, :3] @ wrist_offset
    record_vector("preparación", "—", "centro muñeca inicial", center, "m", xyz_labels)
    record("preparación", "—", "estimación del centro", "mínimos cuadrados", detail="Intersección de las tres rectas de eje en la semilla")
    record("preparación", "—", "error concurrencia inicial", concurrency_error, "m")
    record_vector("preparación", "—", "offset W→herramienta en marco herramienta", wrist_offset, "m", xyz_labels)
    record_vector("preparación", "—", "centro objetivo W*", target_center, "m", xyz_labels)
    record_matrix("preparación", "—", "R objetivo", target[:3, :3], "—")
    record("preparación", "—", "significado de W*", "p* − R* r_WE", detail="El offset fijo se expresa en el marco herramienta y se rota al marco base")

    # Etapa 1: posicionar el centro común de muñeca variando únicamente q1…q4.
    for iteration in range(max_iterations):
        state = dict(zip(names, q))
        axes = _joint_axes(model, state)
        center_now, concurrent = _least_squares_axis_intersection([axes[name] for name in names[-3:]])
        error = target_center - center_now
        norm_before = float(np.linalg.norm(error))
        record_vector("posición del centro", iteration, "q antes", q, "rad", joint_labels)
        record_vector("posición del centro", iteration, "W actual", center_now, "m", xyz_labels)
        record_vector("posición del centro", iteration, "e = W* − W", error, "m", xyz_labels)
        record("posición del centro", iteration, "norma error antes", norm_before, "m")
        record("posición del centro", iteration, "residuo concurrencia", concurrent, "m")
        if norm_before <= position_tolerance:
            record("posición del centro", iteration, "decisión", "convergido; sin actualización")
            break
        jacobian = np.column_stack([
            np.cross(axes[name][1], center_now - axes[name][0]) for name in names[:4]
        ])
        delta_raw = np.linalg.solve(jacobian.T @ jacobian + damping**2 * np.eye(4), jacobian.T @ error)
        largest = float(np.max(np.abs(delta_raw)))
        delta_limited = delta_raw * (max_step / largest) if largest > max_step else delta_raw.copy()
        record_matrix("posición del centro", iteration, "J_W (3×4)", jacobian, "m/rad")
        record_vector("posición del centro", iteration, "Δq DLS antes de limitar", delta_raw, "rad", joint_labels[:4])
        record_vector("posición del centro", iteration, "Δq tras max_step", delta_limited, "rad", joint_labels[:4])
        accepted = False
        scale = 1.0
        for _ in range(12):
            candidate = q.copy()
            candidate[:4] = np.clip(q[:4] + scale * delta_limited, lower[:4], upper[:4])
            candidate_axes = _joint_axes(model, dict(zip(names, candidate)))
            candidate_center, _ = _least_squares_axis_intersection([candidate_axes[name] for name in names[-3:]])
            if np.linalg.norm(target_center - candidate_center) < norm_before - 1e-12:
                q = candidate
                accepted = True
                break
            scale *= 0.5
        if not accepted:
            raise RuntimeError(f"La búsqueda lineal de posición se estancó en iteración {iteration}")
        state_after = dict(zip(names, q))
        axes_after = _joint_axes(model, state_after)
        center_after, _ = _least_squares_axis_intersection([axes_after[name] for name in names[-3:]])
        record("posición del centro", iteration, "factor búsqueda lineal", scale)
        record_vector("posición del centro", iteration, "q después", q, "rad", joint_labels)
        record_vector("posición del centro", iteration, "W después", center_after, "m", xyz_labels)
        record("posición del centro", iteration, "norma error después", float(np.linalg.norm(target_center - center_after)), "m")
    else:
        raise RuntimeError("El subproblema de posición agotó max_iterations")

    # Etapa 2: fijar q1…q4 y orientar solo la muñeca q5…q7.
    for iteration in range(max_iterations):
        state = dict(zip(names, q))
        current_pose = model.fk(state)
        error = _rotation_vector(target[:3, :3] @ current_pose[:3, :3].T)
        norm_before = float(np.linalg.norm(error))
        record_vector("orientación de muñeca", iteration, "q antes", q, "rad", joint_labels)
        record_vector("orientación de muñeca", iteration, "e_R = Log(R* Rᵀ)", error, "rad", rot_labels)
        record("orientación de muñeca", iteration, "norma error antes", norm_before, "rad")
        if norm_before <= orientation_tolerance:
            record("orientación de muñeca", iteration, "decisión", "convergido; sin actualización")
            break
        axes = _joint_axes(model, state)
        jacobian = np.column_stack([axes[name][1] for name in names[-3:]])
        delta_raw = np.linalg.solve(jacobian.T @ jacobian + damping**2 * np.eye(3), jacobian.T @ error)
        largest = float(np.max(np.abs(delta_raw)))
        delta_limited = delta_raw * (max_step / largest) if largest > max_step else delta_raw.copy()
        record_matrix("orientación de muñeca", iteration, "Jω (3×3)", jacobian, "1/rad")
        record_vector("orientación de muñeca", iteration, "Δq DLS antes de limitar", delta_raw, "rad", joint_labels[-3:])
        record_vector("orientación de muñeca", iteration, "Δq tras max_step", delta_limited, "rad", joint_labels[-3:])
        accepted = False
        scale = 1.0
        for _ in range(12):
            candidate = q.copy()
            candidate[-3:] = np.clip(q[-3:] + scale * delta_limited, lower[-3:], upper[-3:])
            candidate_pose = model.fk(dict(zip(names, candidate)))
            candidate_error = _rotation_vector(target[:3, :3] @ candidate_pose[:3, :3].T)
            if np.linalg.norm(candidate_error) < norm_before - 1e-12:
                q = candidate
                accepted = True
                break
            scale *= 0.5
        if not accepted:
            raise RuntimeError(f"La búsqueda lineal de orientación se estancó en iteración {iteration}")
        state_after = dict(zip(names, q))
        pose_after = model.fk(state_after)
        error_after = _rotation_vector(target[:3, :3] @ pose_after[:3, :3].T)
        record("orientación de muñeca", iteration, "factor búsqueda lineal", scale)
        record_vector("orientación de muñeca", iteration, "q después", q, "rad", joint_labels)
        record_vector("orientación de muñeca", iteration, "error orientación después", error_after, "rad", rot_labels)
        record("orientación de muñeca", iteration, "norma error después", float(np.linalg.norm(error_after)), "rad")
    else:
        raise RuntimeError("El subproblema de orientación agotó max_iterations")

    final_pose = model.fk(dict(zip(names, q)))
    _, final_position_error, final_orientation_error = pose_error(target, final_pose)
    record_vector("verificación final", "—", "q solución", q, "rad", joint_labels)
    record_vector("verificación final", "—", "posición alcanzada", final_pose[:3, 3], "m", xyz_labels)
    record_matrix("verificación final", "—", "orientación alcanzada", final_pose[:3, :3], "—")
    record("verificación final", "—", "error posición completa", final_position_error, "m")
    record("verificación final", "—", "error orientación completa", final_orientation_error, "rad")
    record("verificación final", "—", "resultado", "convergido" if final_position_error <= position_tolerance and final_orientation_error <= orientation_tolerance else "fuera de tolerancia")
    rows += [[], ["Lectura de la traza", "Las dos primeras etapas son iterativas: el brazo (q1…q4) posiciona W y la muñeca (q5…q7) corrige orientación. J es geométrico, Δq resuelve mínimos cuadrados amortiguados, max_step limita la actualización y el factor registra la búsqueda lineal."],
             ["Nota de modelo", "La muñeca del modelo Gen3 local es casi esférica: el residuo inicial de concurrencia queda anotado arriba y se acepta según concurrency_tolerance; al final se mide la pose completa con la FK DH1."],
             ["Regeneración", "Este CSV es una traza numérica de la pose de mci_gen3.yaml y la semilla de mci_gen3_dls.yaml, no una calculadora de hoja de cálculo. Cambia target_pose o cualquiera de las semillas y ejecuta tools/generar_csv.py para obtener una nueva traza."],
             ["Convenciones", "R* R_actualᵀ y los errores de posición están expresados en el marco base; los joints revolutos y los incrementos se expresan en radianes."],
    ]
    save("mci-gen3-desacoplado-iteraciones.csv", rows)


def gen3_decoupling_calculator(iterations: int = 10) -> None:
    """Hoja editable del desacoplo aproximado: centra la muñeca y orienta q5…q7."""
    config = yaml.safe_load((MODEL_SRC / "config" / "mci_gen3.yaml").read_text(encoding="utf-8"))
    seed_config = yaml.safe_load((MODEL_SRC / "config" / "mci_gen3_dls.yaml").read_text(encoding="utf-8"))
    model = get_model("kinova_gen3")
    names = model.joint_names
    q0 = [float(seed_config["seed"][name]) for name in names]
    seed_state = dict(zip(names, q0))
    axes = _joint_axes(model, seed_state)
    wrist_center, _ = _least_squares_axis_intersection([axes[name] for name in names[-3:]])
    seed_pose = model.fk(seed_state)
    tool_offset = seed_pose[:3, :3].T @ (seed_pose[:3, 3] - wrist_center)
    damping = float(config.get("damping", .05))
    max_step = float(config.get("max_step", .25))
    rows: list[list[object]] = [
        ["Calculadora MCI — Kinova Gen3 — desacoplo iterativo editable"],
        ["Edita x,y,z,roll,pitch,yaw: se recalculan centro, Jacobianos, incrementos y 10 pasos para posición y orientación."],
        ["Entrada", "Valor"],
        ["x objetivo (m)", config["target_pose"][0]], ["y objetivo (m)", config["target_pose"][1]],
        ["z objetivo (m)", config["target_pose"][2]], ["roll objetivo (rad)", config["target_pose"][3]],
        ["pitch objetivo (rad)", config["target_pose"][4]], ["yaw objetivo (rad)", config["target_pose"][5]],
        ["damping λ", damping], ["max_step", max_step],
        ["r_WE en X de herramienta (m)", float(tool_offset[0])],
        ["r_WE en Y de herramienta (m)", float(tool_offset[1])],
        ["r_WE en Z de herramienta (m)", float(tool_offset[2])],
        ["q inicial (rad)", *q0], ["orden articular", *names], [],
        ["R objetivo = Rz(yaw) Ry(pitch) Rx(roll)"], ["fila", "c1", "c2", "c3"],
    ]

    def col(number: int) -> str:
        out = ""
        while number:
            number, remainder = divmod(number - 1, 26)
            out = chr(65 + remainder) + out
        return out

    def cell(row: int, column: int) -> str:
        return f"${col(column)}${row}"

    def add_matrix(label: str, values: list[list[object]]) -> int:
        width = max((len(row) for row in values), default=1)
        rows.append([label, *[f"c{i+1}" for i in range(width)]])
        first = len(rows) + 1
        for index, values_row in enumerate(values, 1):
            rows.append([index, *values_row])
        return first

    def add_vector(label: str, values: list[object]) -> int:
        rows.append([label])
        first = len(rows) + 1
        for index, value in enumerate(values, 1):
            rows.append([index, value])
        return first

    def constant_matrix(label: str, matrix: np.ndarray) -> int:
        return add_matrix(label, [[float(value) for value in row] for row in matrix])

    def matrix_product(label: str, left: int, right: int, size: int = 4) -> int:
        values = []
        for i in range(size):
            out = []
            for j in range(size):
                terms = [f"{cell(left+i,2+k)}*{cell(right+k,2+j)}" for k in range(size)]
                out.append("=" + "+".join(terms))
            values.append(out)
        return add_matrix(label, values)

    roll, pitch, yaw = "$B$7", "$B$8", "$B$9"
    cy, sy, cp, sp, cr, sr = (f"COS({yaw})", f"SIN({yaw})", f"COS({pitch})", f"SIN({pitch})",
                               f"COS({roll})", f"SIN({roll})")
    rotation = [
        [f"={cy}*{cp}", f"={cy}*{sp}*{sr}-{sy}*{cr}", f"={cy}*{sp}*{cr}+{sy}*{sr}"],
        [f"={sy}*{cp}", f"={sy}*{sp}*{sr}+{cy}*{cr}", f"={sy}*{sp}*{cr}-{cy}*{sr}"],
        [f"=-{sp}", f"={cp}*{sr}", f"={cp}*{cr}"],
    ]
    target_rotation = add_matrix("R*", rotation)
    target_center = add_vector("W* = p* − R* r_WE", [
        "=$B$" + str(4+i) + "-(" + "+".join(
            f"{cell(target_rotation+i,2+k)}*{cell(12+k,2)}" for k in range(3)
        ) + ")" for i in range(3)
    ])
    state_row = 15

    def forward_state(iteration: str) -> tuple[int, list[int]]:
        q_refs = [cell(state_row, 2+i) for i in range(7)]
        start = constant_matrix(f"T base — {iteration}", model.base)
        prefix_rows: list[int] = []
        for joint_index, (joint, q_ref) in enumerate(zip(model.rows, q_refs), 1):
            prefix_rows.append(start)
            angle = f"({q_ref}+({joint.theta_offset:.16g}))" if joint.kind != "prismatic" else f"({joint.theta_offset:.16g})"
            distance = f"({joint.d:.16g}+({joint.q_sign:.16g})*{q_ref})" if joint.kind == "prismatic" else f"({joint.d:.16g})"
            ct, st = f"COS({angle})", f"SIN({angle})"
            ca, sa = f"COS({joint.alpha:.16g})", f"SIN({joint.alpha:.16g})"
            transform = [
                [f"={ct}", f"=-{st}*{ca}", f"={st}*{sa}", f"={joint.a:.16g}*{ct}"],
                [f"={st}", f"={ct}*{ca}", f"=-{ct}*{sa}", f"={joint.a:.16g}*{st}"],
                ["=0", f"={sa}", f"={ca}", f"={distance}"],
                ["=0", "=0", "=0", "=1"],
            ]
            a_start = add_matrix(f"A{joint_index} DH1 — {iteration}", transform)
            start = matrix_product(f"T0{joint_index} — {iteration}", start, a_start)
        tool = constant_matrix(f"T herramienta — {iteration}", model.tool)
        final = matrix_product(f"T efector — {iteration}", start, tool)
        return final, prefix_rows

    def center_calculation(prefix_rows: list[int], iteration: int) -> tuple[int, int]:
        wrist_prefix = prefix_rows[-3:]
        h = []
        b = []
        for i in range(3):
            hrow = []
            for j in range(3):
                terms = [f"({1 if i == j else 0}-{cell(prefix+i,4)}*{cell(prefix+j,4)})"
                         for prefix in wrist_prefix]
                hrow.append("=" + "+".join(terms))
            h.append(hrow)
            contributions = []
            for prefix in wrist_prefix:
                dot = "+".join(f"{cell(prefix+k,4)}*{cell(prefix+k,5)}" for k in range(3))
                contributions.append(f"({cell(prefix+i,5)}-{cell(prefix+i,4)}*({dot}))")
            b.append("=" + "+".join(contributions))
        h_start = add_matrix(f"H_W = Σ(I−zzᵀ) — iteración {iteration}", h)
        b_start = add_vector(f"b_W — iteración {iteration}", b)
        center = add_vector(f"W(q) — iteración {iteration}", [
            f"=INDEX(MMULT(MINVERSE($B${h_start}:$D${h_start+2});$B${b_start}:$B${b_start+2});{i+1};1)"
            for i in range(3)
        ])
        return center, h_start

    for iteration in range(1, iterations+1):
        rows += [[], [f"POSICIÓN DEL CENTRO — ITERACIÓN {iteration}"],
                 ["q_k", *[f"={cell(state_row,2+i)}" for i in range(7)]]]
        qrefs = [cell(state_row, 2+i) for i in range(7)]
        final, prefix = forward_state(f"posición {iteration}")
        center, _ = center_calculation(prefix, iteration)
        error = add_vector(f"e_W = W*−W — iteración {iteration}", [
            f"={cell(target_center+i,2)}-{cell(center+i,2)}" for i in range(3)
        ])
        jacobian = []
        for component in range(3):
            row = []
            for joint_index in range(4):
                pfx = prefix[joint_index]
                ox, oy, oz = (cell(pfx+i,5) for i in range(3))
                zx, zy, zz = (cell(pfx+i,4) for i in range(3))
                cx, cy_, cz = (cell(center+i,2) for i in range(3))
                row.append([f"={zy}*({cz}-{oz})-{zz}*({cy_}-{oy})",
                            f"={zz}*({cx}-{ox})-{zx}*({cz}-{oz})",
                            f"={zx}*({cy_}-{oy})-{zy}*({cx}-{ox})"][component])
            jacobian.append(row)
        jstart = add_matrix(f"J_W (3×4) — iteración {iteration}", jacobian)
        gram = []
        for i in range(4):
            gram.append(["=(" + "+".join(f"{cell(jstart+k,2+i)}*{cell(jstart+k,2+j)}" for k in range(3))
                         + ("+$B$10^2" if i == j else "") + ")" for j in range(4)])
        gstart = add_matrix(f"J_WᵀJ_W+λ²I — iteración {iteration}", gram)
        bvec = ["=" + "+".join(f"{cell(jstart+k,2+i)}*{cell(error+k,2)}" for k in range(3)) for i in range(4)]
        bstart = add_vector(f"J_Wᵀe_W — iteración {iteration}", bvec)
        delta = [f"=INDEX(MMULT(MINVERSE($B${gstart}:$E${gstart+3});$B${bstart}:$B${bstart+3});{i+1};1)" for i in range(4)]
        delta_row = len(rows)+1
        rows.append(["Δq brazo sin escala", *delta])
        drefs = [cell(delta_row,2+i) for i in range(4)]
        scale_row = add_vector(f"escala max_step — iteración {iteration}", [
            f"=IF(MAX({';'.join('ABS('+ref+')' for ref in drefs)})<1E-12;1;MIN(1;$B$11/MAX({';'.join('ABS('+ref+')' for ref in drefs)})))"
        ])
        scale_ref = cell(scale_row,2)
        qnext = [f"={qrefs[i]}+{scale_ref}*{drefs[i]}" if i<4 else f"={qrefs[i]}" for i in range(7)]
        next_row = len(rows)+1
        rows.append(["q tras paso de posición", *qnext])
        state_row = next_row

    # Con q1…q4 ya actualizados, el segundo bloque corrige solo q5…q7.
    for iteration in range(1, iterations+1):
        rows += [[], [f"ORIENTACIÓN DE MUÑECA — ITERACIÓN {iteration}"],
                 ["q_k", *[f"={cell(state_row,2+i)}" for i in range(7)]]]
        qrefs = [cell(state_row, 2+i) for i in range(7)]
        final, prefix = forward_state(f"orientación {iteration}")
        qmat = []
        for i in range(3):
            qmat.append(["=" + "+".join(f"{cell(target_rotation+i,2+k)}*{cell(final+j,4+k)}" for k in range(3))
                         for j in range(3)])
        qstart = add_matrix(f"Q=R*Rᵀ — iteración {iteration}", qmat)
        trace = "+".join(cell(qstart+i,2+i) for i in range(3))
        theta = add_vector(f"θ orientación — iteración {iteration}", [f"=ACOS(MAX(-1;MIN(1;({trace}-1)/2)))"])
        factor = add_vector(f"factor Log — iteración {iteration}", [
            f"=IF(ABS({cell(theta,2)})<1E-7;0.5;{cell(theta,2)}/(2*SIN({cell(theta,2)})))"
        ])
        fref = cell(factor,2)
        pairs = [(2,3),(3,1),(1,2)]
        error = add_vector(f"e_R=Log(R*Rᵀ) — iteración {iteration}", [
            f"={fref}*({cell(qstart+b-1,2+a-1)}-{cell(qstart+a-1,2+b-1)})" for a,b in pairs
        ])
        jstart = add_matrix(f"Jω de muñeca (3×3) — iteración {iteration}", [
            [f"={cell(prefix[-3+j],4+i)}" for j in range(3)] for i in range(3)
        ])
        gram = []
        for i in range(3):
            gram.append(["=(" + "+".join(f"{cell(jstart+k,2+i)}*{cell(jstart+k,2+j)}" for k in range(3))
                         + ("+$B$10^2" if i==j else "") + ")" for j in range(3)])
        gstart = add_matrix(f"JωᵀJω+λ²I — iteración {iteration}", gram)
        bvec = ["=" + "+".join(f"{cell(jstart+k,2+i)}*{cell(error+k,2)}" for k in range(3)) for i in range(3)]
        bstart = add_vector(f"Jωᵀe_R — iteración {iteration}", bvec)
        delta = [f"=INDEX(MMULT(MINVERSE($B${gstart}:$D${gstart+2});$B${bstart}:$B${bstart+2});{i+1};1)" for i in range(3)]
        delta_row = len(rows)+1
        rows.append(["Δq muñeca sin escala", *["=0"]*4, *delta])
        drefs = [cell(delta_row,6+i) for i in range(3)]
        scale_row = add_vector(f"escala max_step — iteración {iteration}", [
            f"=IF(MAX({';'.join('ABS('+ref+')' for ref in drefs)})<1E-12;1;MIN(1;$B$11/MAX({';'.join('ABS('+ref+')' for ref in drefs)})))"
        ])
        scale_ref = cell(scale_row,2)
        qnext = [f"={qrefs[i]}" if i<4 else f"={qrefs[i]}+{scale_ref}*{drefs[i-4]}" for i in range(7)]
        next_row = len(rows)+1
        rows.append(["q tras paso de orientación", *qnext])
        state_row = next_row

    final, _ = forward_state("verificación final")
    qfinal = add_matrix("Q final = R*Rᵀ", [[
        "=" + "+".join(f"{cell(target_rotation+i,2+k)}*{cell(final+j,4+k)}" for k in range(3))
        for j in range(3)] for i in range(3)])
    qtrace = "+".join(cell(qfinal+i,2+i) for i in range(3))
    rows += [[], ["VERIFICACIÓN DE POSE FINAL"],
             ["Error posición final (m)",
              f"=SQRT(($B$4-{cell(final,5)})^2+($B$5-{cell(final+1,5)})^2+($B$6-{cell(final+2,5)})^2)"],
             ["Error orientación final (rad)", f"=ACOS(MAX(-1;MIN(1;({qtrace}-1)/2)))"],
             ["Alcance", "La hoja muestra diez actualizaciones DLS para posicionar el centro y diez para orientar la muñeca. Editar las seis componentes objetivo recalcula toda la secuencia."],
             ["Limitaciones", "Se usa intersección de mínimos cuadrados por la falta de concurrencia exacta de 0.175 mm del modelo local. La hoja limita max_step, pero omite límites articulares y búsqueda lineal; el nodo ROS 2 sí los comprueba."],
             ["Pseudoinversa de la intersección", "H_W=Σ(I−zzᵀ), b_W=Σ(I−zzᵀ)o y W=H_W⁻¹b_W. Esta minimización encuentra el punto más cercano común a las tres rectas de eje."],
             ["Orientación", "e_R=Log(R*R_actualᵀ); Jω contiene los ejes de las tres juntas de muñeca expresados en la base. Se corrige la orientación tras terminar las actualizaciones del centro."],
    ]
    save("mci-gen3-desacoplado-iterativo.csv", rows)


if __name__ == "__main__":
    scara_geometric()
    ur5e_analytic()
    gen3_wrist_center()
    for robot, configs in {
        "scara_rrp": {"pinv": "mci_scara_pinv.yaml", "dls": "mci_scara_dls.yaml"},
        "ur5e": {"pinv": "mci_ur5e_pinv.yaml", "dls": "mci_ur5e_dls.yaml"},
        "kinova_gen3": {"pinv": "mci_gen3_pinv.yaml", "dls": "mci_gen3_dls.yaml"},
    }.items():
        for method, config_name in configs.items():
            iterative_calculator(robot, method, config_name)
    gen3_decoupling_trace()
    gen3_decoupling_calculator()
