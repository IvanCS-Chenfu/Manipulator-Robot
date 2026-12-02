"""Contrasta el modelo propio del proyecto con Pinocchio en estados reproducibles."""

from __future__ import annotations

import argparse
import csv
import json
import os
from pathlib import Path
import site
import sys

from ament_index_python.packages import get_package_share_directory
import numpy as np
import yaml

from manipulator_core.dynamics import RigidBodyDynamics
from manipulator_core.jacobian import geometric_jacobian
from manipulator_core.urdf_graph import build_kinematic_graph, forward_kinematics


ROBOTS = ("scara_rrp", "ur5e", "kinova_gen3")
CSV_FIELDS = (
    "robot", "sample", "quantity", "units", "max_absolute_error",
    "relative_l2_error", "reference_l2_norm", "absolute_tolerance",
    "relative_tolerance", "passed", "q", "q_dot", "q_ddot", "gravity_base",
)


def _load_pinocchio():
    """Permite usar un wheel en venv desde el Python del workspace ROS 2."""
    paths = os.environ.get("PINOCCHIO_PYTHON_SITES", "")
    for path in paths.split(os.pathsep):
        if path:
            site.addsitedir(path)
    try:
        import pinocchio as pin
    except ImportError as error:
        raise RuntimeError(
            "No se puede importar Pinocchio. Instala el paquete ROS del sistema o crea el "
            "entorno indicado en README.md y exporta PINOCCHIO_PYTHON_SITES."
        ) from error
    return pin


def _json_vector(values: dict[str, float]) -> str:
    return json.dumps(values, sort_keys=True, separators=(",", ":"), allow_nan=False)


def _joint_bounds(joint, sampling: dict) -> tuple[float, float]:
    if joint.kind == "continuous":
        low, high = map(float, sampling["continuous_position_rad"])
    elif joint.lower is not None and joint.upper is not None:
        low, high = float(joint.lower), float(joint.upper)
        margin = (high - low) * float(sampling["bounded_position_margin_fraction"])
        low, high = low + margin, high - margin
    else:
        raise ValueError(
            f"El joint {joint.name!r} no tiene límites finitos y no es continuo; "
            "el comparador no inventará un rango de muestreo."
        )
    if not low < high:
        raise ValueError(f"El rango de muestreo no es válido para {joint.name!r}")
    return low, high


def _sample_states(graph, count: int, seed: int, sampling: dict):
    if count < 1:
        raise ValueError("samples debe ser mayor que cero")
    rng = np.random.default_rng(seed)
    joints = [joint for joint in graph.fixed_and_movable_chain if joint.kind != "fixed"]
    ranges = {joint.name: _joint_bounds(joint, sampling) for joint in joints}
    states = []
    for sample_index in range(count):
        positions: dict[str, float] = {}
        velocities: dict[str, float] = {}
        accelerations: dict[str, float] = {}
        for joint in joints:
            low, high = ranges[joint.name]
            if sample_index == 0:
                position = min(max(0.0, low), high)
                velocity = 0.0
                acceleration = 0.0
            else:
                position = float(rng.uniform(low, high))
                if joint.kind == "prismatic":
                    velocity_range = sampling["prismatic_velocity_m_s"]
                    acceleration_range = sampling["prismatic_acceleration_m_s2"]
                else:
                    velocity_range = sampling["revolute_velocity_rad_s"]
                    acceleration_range = sampling["revolute_acceleration_rad_s2"]
                velocity = float(rng.uniform(*velocity_range))
                acceleration = float(rng.uniform(*acceleration_range))
            positions[joint.name] = position
            velocities[joint.name] = velocity
            accelerations[joint.name] = acceleration
        states.append((positions, velocities, accelerations))
    return states


class PinocchioModel:
    """Alinea los órdenes y marcos de Pinocchio con el contrato de manipulator_core."""

    def __init__(self, pin, urdf_xml: str, joint_names: tuple[str, ...],
                 base_link: str, tip_link: str):
        self.pin = pin
        try:
            self.model = pin.buildModelFromXML(urdf_xml)
        except Exception as error:
            raise RuntimeError(f"Pinocchio no pudo cargar el URDF expandido: {error}") from error
        self.data = self.model.createData()
        self.joint_names = tuple(joint_names)
        self.joint_ids = {}
        for name in self.joint_names:
            joint_id = self.model.getJointId(name)
            if joint_id == 0 or joint_id >= self.model.njoints:
                raise ValueError(f"Pinocchio no contiene el joint {name!r}")
            joint_model = self.model.joints[joint_id]
            if joint_model.nv != 1:
                raise ValueError(
                    f"El joint {name!r} tiene nv={joint_model.nv}; solo se comparan "
                    "articulaciones escalares admitidas por el núcleo propio."
                )
            self.joint_ids[name] = joint_id

        model_joint_names = tuple(self.model.names[1:])
        if set(model_joint_names) != set(self.joint_names):
            extra = sorted(set(model_joint_names) - set(self.joint_names))
            missing = sorted(set(self.joint_names) - set(model_joint_names))
            raise ValueError(
                f"Los joints URDF no coinciden con la cadena seleccionada; "
                f"fuera de cadena={extra}, ausentes={missing}."
            )
        self.velocity_indices = [self.model.joints[self.joint_ids[name]].idx_v
                                 for name in self.joint_names]
        self.base_frame_id = self._frame_id(base_link)
        self.tip_frame_id = self._frame_id(tip_link)

    def _frame_id(self, name: str) -> int:
        frame_id = self.model.getFrameId(name)
        if frame_id >= len(self.model.frames) or self.model.frames[frame_id].name != name:
            raise ValueError(f"Pinocchio no contiene el frame URDF {name!r}")
        return frame_id

    def state_vectors(self, positions, velocities, accelerations):
        tangent_position = np.zeros(self.model.nv)
        q_dot = np.zeros(self.model.nv)
        q_ddot = np.zeros(self.model.nv)
        for name in self.joint_names:
            index = self.model.joints[self.joint_ids[name]].idx_v
            tangent_position[index] = positions[name]
            q_dot[index] = velocities[name]
            q_ddot[index] = accelerations[name]
        q = self.pin.integrate(self.model, self.pin.neutral(self.model), tangent_position)
        return q, q_dot, q_ddot

    def compare_state(self, positions, velocities, accelerations, gravity_base):
        pin = self.pin
        q, q_dot, q_ddot = self.state_vectors(positions, velocities, accelerations)
        pin.forwardKinematics(self.model, self.data, q)
        pin.updateFramePlacements(self.model, self.data)
        base_in_root = self.data.oMf[self.base_frame_id]
        tip_in_root = self.data.oMf[self.tip_frame_id]
        tip_in_base = base_in_root.inverse() * tip_in_root

        # LWA sitúa el punto en el efector, pero expresa las componentes en el root.
        # El núcleo propio las expresa en base_link y ordena [lineal, angular].
        jacobian_root = pin.computeFrameJacobian(
            self.model, self.data, q, self.tip_frame_id,
            pin.ReferenceFrame.LOCAL_WORLD_ALIGNED,
        )
        root_to_base_rotation = base_in_root.rotation.T
        jacobian_base = np.vstack((
            root_to_base_rotation @ jacobian_root[:3, :],
            root_to_base_rotation @ jacobian_root[3:, :],
        ))
        jacobian_base = jacobian_base[:, self.velocity_indices]

        gravity_root = base_in_root.rotation @ np.asarray(gravity_base, dtype=float)
        self.model.gravity = pin.Motion(gravity_root, np.zeros(3))
        mass_matrix = pin.crba(self.model, self.data, q)
        mass_matrix = np.triu(mass_matrix) + np.triu(mass_matrix, 1).T
        index = self.velocity_indices
        mass_matrix = mass_matrix[np.ix_(index, index)]
        gravity = pin.computeGeneralizedGravity(self.model, self.data, q)[index]
        nonlinear = pin.nonLinearEffects(self.model, self.data, q, q_dot)[index]
        coriolis = nonlinear - gravity
        inverse_dynamics = pin.rnea(self.model, self.data, q, q_dot, q_ddot)[index]

        return tip_in_base, jacobian_base, mass_matrix, coriolis, gravity, inverse_dynamics


def _metric_row(robot, sample, quantity, units, own_value, pin_value, tolerance, inputs):
    own_array = np.asarray(own_value, dtype=float)
    reference = np.asarray(pin_value, dtype=float)
    absolute = np.abs(own_array - reference)
    absolute_tolerance = float(tolerance["absolute"])
    relative_tolerance = float(tolerance["relative"])
    passed = bool(np.all(absolute <= absolute_tolerance + relative_tolerance * np.abs(reference)))
    reference_norm = float(np.linalg.norm(reference))
    relative_error = ("n/a" if reference_norm <= absolute_tolerance else
                      f"{float(np.linalg.norm(own_array - reference) / reference_norm):.12g}")
    return {
        "robot": robot,
        "sample": sample,
        "quantity": quantity,
        "units": units,
        "max_absolute_error": f"{float(np.max(absolute, initial=0.0)):.12g}",
        "relative_l2_error": relative_error,
        "reference_l2_norm": f"{reference_norm:.12g}",
        "absolute_tolerance": f"{absolute_tolerance:.12g}",
        "relative_tolerance": f"{relative_tolerance:.12g}",
        "passed": str(passed).lower(),
        **inputs,
    }


def _load_config(path: str | None) -> dict:
    if path:
        config_path = Path(path).expanduser().resolve()
    else:
        config_path = Path(get_package_share_directory(
            "manipulator_pinocchio_comparison")) / "config" / "comparison.yaml"
    config = yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
    if not isinstance(config, dict):
        raise ValueError(f"La configuración debe ser un mapa YAML: {config_path}")
    return config


def _robot_models(robot: str, chain: dict, mcd_share: Path, pin):
    # La misma expansión xacro alimenta ambos backends; así comparten end_effector y URDF.
    source_candidates = (
        mcd_share.parents[3] / "src" / "manipulator_mcd",
        mcd_share.parents[2] / "src" / "manipulator_mcd",
    )
    source_package = next(
        (candidate for candidate in source_candidates
         if (candidate / "manipulator_mcd" / "scene.py").is_file()),
        None,
    )
    if source_package is not None and str(source_package) not in sys.path:
        sys.path.insert(0, str(source_package))
    from manipulator_mcd.scene import expanded_urdf

    urdf_xml = expanded_urdf(str(mcd_share), robot)
    base_link, tip_link = str(chain["base_link"]), str(chain["tip_link"])
    own_graph = build_kinematic_graph(urdf_xml, base_link, tip_link)
    own_model = RigidBodyDynamics(urdf_xml, base_link, tip_link)
    if own_graph.joint_names != own_model.joint_names:
        raise RuntimeError(f"Orden inconsistente en el núcleo propio para {robot}")
    reference = PinocchioModel(pin, urdf_xml, own_graph.joint_names, base_link, tip_link)
    return own_graph, own_model, reference


def compare_robot(robot: str, chain: dict, mcd_share: Path, pin, config: dict,
                  sample_count: int, seed: int) -> list[dict]:
    graph, own_model, reference = _robot_models(robot, chain, mcd_share, pin)
    states = _sample_states(graph, sample_count, seed, config["sampling"])
    gravity = tuple(float(value) for value in config["gravity_base"])
    rows = []
    quantities = (
        ("position_m", "m"),
        ("orientation_rad", "rad"),
        ("jacobian_linear", "m/rad o adimensional"),
        ("jacobian_angular", "rad/rad"),
        ("mass_matrix", "SI por par de articulaciones"),
        ("coriolis_vector", "N·m o N"),
        ("gravity_vector", "N·m o N"),
        ("inverse_dynamics", "N·m o N"),
    )
    for sample_index, (positions, velocities, accelerations) in enumerate(states):
        own_kinematics = forward_kinematics(graph, positions)
        own_jacobian = geometric_jacobian(graph, positions).matrix
        own_dynamics = own_model.compute(positions, velocities, accelerations, gravity)
        (pin_pose, pin_jacobian, pin_mass, pin_coriolis,
         pin_gravity, pin_inverse_dynamics) = reference.compare_state(
            positions, velocities, accelerations, gravity)

        rotation_error = pin.log3(own_kinematics[:3, :3].T @ pin_pose.rotation)
        pin_damping = own_dynamics.damping.copy()
        own_rigid_body_tau = own_dynamics.torque - own_dynamics.damping
        # RNEA de Pinocchio no incorpora el término viscoso leído del URDF;
        # se suma el mismo B*q_dot en ambas salidas totales.
        pin_total_tau = pin_inverse_dynamics + pin_damping
        inputs = {
            "q": _json_vector(positions),
            "q_dot": _json_vector(velocities),
            "q_ddot": _json_vector(accelerations),
            "gravity_base": json.dumps(gravity, separators=(",", ":")),
        }
        values = {
            "position_m": (own_kinematics[:3, 3], pin_pose.translation),
            "orientation_rad": (np.linalg.norm(rotation_error), 0.0),
            "jacobian_linear": (own_jacobian[:3, :], pin_jacobian[:3, :]),
            "jacobian_angular": (own_jacobian[3:, :], pin_jacobian[3:, :]),
            "mass_matrix": (own_dynamics.mass_matrix, pin_mass),
            "coriolis_vector": (own_dynamics.coriolis, pin_coriolis),
            "gravity_vector": (own_dynamics.gravity, pin_gravity),
            "inverse_dynamics": (own_rigid_body_tau + own_dynamics.damping, pin_total_tau),
        }
        for quantity, units in quantities:
            own_value, pin_value = values[quantity]
            tolerance = config["tolerances"][quantity]
            row = _metric_row(robot, sample_index, quantity, units, own_value,
                              pin_value, tolerance, inputs)
            rows.append(row)
    return rows


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description="Compara MCD, Jacobiano y dinámica del núcleo propio con Pinocchio."
    )
    parser.add_argument("--robot", choices=("all", *ROBOTS), default="all")
    parser.add_argument("--samples", type=int, default=None,
                        help="Cantidad total por robot; el primer estado es la postura neutral.")
    parser.add_argument("--seed", type=int, default=None,
                        help="Semilla para reproducir los estados restantes.")
    parser.add_argument("--config", default="", help="Configuración YAML alternativa.")
    parser.add_argument("--output", default="results/comparison.csv",
                        help="CSV de salida con errores y estados comparados.")
    args = parser.parse_args(argv)

    try:
        pin = _load_pinocchio()
        config = _load_config(args.config or None)
        sample_count = int(args.samples if args.samples is not None else config["samples"])
        seed = int(args.seed if args.seed is not None else config["seed"])
        mcd_share = Path(get_package_share_directory("manipulator_mcd")).resolve()
        chain_config = yaml.safe_load(
            (mcd_share / "config" / "mcd.yaml").read_text(encoding="utf-8")
        )
        selected = ROBOTS if args.robot == "all" else (args.robot,)
        rows = []
        for robot_index, robot in enumerate(selected):
            rows.extend(compare_robot(
                robot, chain_config["chains"][robot], mcd_share, pin, config,
                sample_count, seed + robot_index,
            ))
        output = Path(args.output).expanduser().resolve()
        output.parent.mkdir(parents=True, exist_ok=True)
        with output.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=CSV_FIELDS)
            writer.writeheader()
            writer.writerows(rows)

        failed = [row for row in rows if row["passed"] != "true"]
        print(f"Pinocchio {pin.__version__}; estados por robot={sample_count}; semilla={seed}")
        print(f"CSV: {output}")
        print(f"Comparaciones: {len(rows)}; fuera de tolerancia: {len(failed)}")
        for robot in selected:
            robot_rows = [row for row in rows if row["robot"] == robot]
            worst = max(float(row["max_absolute_error"]) for row in robot_rows)
            print(f"{robot}: {len(robot_rows)} métricas; error absoluto máximo={worst:.3g}")
        return 2 if failed else 0
    except (KeyError, OSError, RuntimeError, ValueError, yaml.YAMLError) as error:
        print(f"Error de comparación: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
