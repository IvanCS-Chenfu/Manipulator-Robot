from datetime import datetime
from pathlib import Path
import sys
import tempfile
import uuid
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from manipulator_core.dynamics import RigidBodyDynamics
from manipulator_core.pinocchio_dynamics import PinocchioRigidBodyDynamics


def _find_mcd_share():
    mcd_prefix = Path(get_package_prefix("manipulator_mcd"))
    isolated = mcd_prefix.parent / "manipulator_mcd" / "share" / "manipulator_mcd"
    merged = mcd_prefix / "share" / "manipulator_mcd"
    if isolated.is_dir():
        return isolated
    if merged.is_dir():
        return merged
    return Path(get_package_share_directory("manipulator_mcd"))


def _joint_description(urdf_xml, joint_names):
    root = ET.fromstring(urdf_xml)
    by_name = {item.get("name"): item for item in root.findall("joint")}
    types, lower, upper, effort = [], [], [], []
    for name in joint_names:
        element = by_name.get(name)
        if element is None:
            raise RuntimeError(f"No se encuentra el joint {name!r} en el URDF expandido")
        kind = element.get("type", "")
        limit = element.find("limit")
        if limit is None:
            raise RuntimeError(f"El joint {name!r} no tiene límites en el URDF")
        effort_limit = float(limit.get("effort", "nan"))
        if effort_limit <= 0.0:
            raise RuntimeError(f"El joint {name!r} no declara un límite de esfuerzo positivo")
        if kind == "continuous":
            lo, hi = -3.141592653589793, 3.141592653589793
        else:
            lo = float(limit.get("lower", "nan"))
            hi = float(limit.get("upper", "nan"))
        if not (lo < hi):
            raise RuntimeError(f"Límites de posición no válidos para {name!r}")
        types.append(kind)
        lower.append(lo)
        upper.append(hi)
        effort.append(effort_limit)
    return types, lower, upper, effort


def _launch_nodes(context):
    package_share = Path(get_package_share_directory("manipulator_joint_trajectory"))
    config_path = Path(LaunchConfiguration("config").perform(context)).resolve()
    config = yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
    backend_argument = LaunchConfiguration("backend").perform(context).strip()
    dynamics_backend = backend_argument or str(config.get("dynamics_backend", "own"))
    if dynamics_backend not in {"own", "pinocchio"}:
        raise RuntimeError("backend debe ser own o pinocchio")
    robot_argument = LaunchConfiguration("robot").perform(context).strip()
    robot = robot_argument or str(config.get("robot", "ur5e"))
    chains = config.get("chains", {})
    if robot not in chains or robot not in {"scara_rrp", "ur5e", "kinova_gen3"}:
        raise RuntimeError("robot debe ser scara_rrp, ur5e o kinova_gen3 y tener una cadena configurada")
    chain = chains[robot]
    joint_names = [str(name) for name in chain.get("joints", [])]
    initial_positions = [float(value) for value in chain.get("initial_positions", [])]
    effort_signs = [float(value) for value in chain.get("gazebo_effort_signs", [])]
    kp = [float(value) for value in chain.get("kp", [])]
    kd = [float(value) for value in chain.get("kd", [])]
    dof = len(joint_names)
    if not dof or any(len(values) != dof for values in
                      (initial_positions, effort_signs, kp, kd)):
        raise RuntimeError(f"La cadena de {robot} necesita joints, inicio, signos, kp y kd del mismo tamaño")
    if any(value not in (-1.0, 1.0) for value in effort_signs):
        raise RuntimeError("gazebo_effort_signs solo admite +1 o -1")

    mcd_share = _find_mcd_share()
    sys.path.insert(0, str(mcd_share))
    from manipulator_mcd.scene import expanded_urdf

    description = expanded_urdf(mcd_share, robot)
    scene_config = dict(config)
    scene_config["robot"] = robot
    backend_type = (RigidBodyDynamics if dynamics_backend == "own"
                    else PinocchioRigidBodyDynamics)
    model = backend_type(description, str(chain["base_link"]), str(chain["tip_link"]))
    if tuple(model.joint_names) != tuple(joint_names):
        raise RuntimeError(
            f"El orden de joints de {robot} en trajectory.yaml no coincide con el URDF: "
            f"{model.joint_names}")
    joint_types, lower, upper, effort_limits = _joint_description(description, joint_names)
    q0 = dict(zip(joint_names, initial_positions))
    zeros = {name: 0.0 for name in joint_names}
    gravity = tuple(float(value) for value in config.get("gravity_base", [0.0, 0.0, -9.81]))
    initial_torque = model.inverse_dynamics(q0, zeros, zeros, gravity)
    initial_efforts = [float(tau) * sign for tau, sign in zip(initial_torque, effort_signs)]

    partition = f"TRAJ_{robot}_{uuid.uuid4().hex[:8]}"
    headless = LaunchConfiguration("headless").perform(context).lower() in {"1", "true", "yes"}
    with_gui = LaunchConfiguration("gui").perform(context).lower() in {"1", "true", "yes"}
    scene_share = mcd_share
    scene_script = scene_share.parents[1] / "lib" / "manipulator_mcd" / "scene"
    gravity_prefix = Path(get_package_prefix("manipulator_gz_gravity"))
    ros_effort_topic = str(config.get("ros_effort_topic", "/manipulator/trajectory/effort"))
    gz_effort_topic = f"/world/empty/model/{robot}/trajectory/effort"
    runtime_config_dir = Path(tempfile.gettempdir()) / "manipulator_robot"
    runtime_config_dir.mkdir(parents=True, exist_ok=True)
    scene_config_path = runtime_config_dir / f"trajectory_scene_{robot}_{uuid.uuid4().hex[:8]}.yaml"
    scene_config_path.write_text(yaml.safe_dump(scene_config, sort_keys=False), encoding="utf-8")
    scene_command = [
        sys.executable, str(scene_script), "--config", str(scene_config_path),
        "--share-dir", str(scene_share), "--partition", partition,
        "--gravity-effort-topic", gz_effort_topic,
        "--gravity-joints", ",".join(joint_names),
        "--gravity-initial-positions", ",".join(str(value) for value in initial_positions),
        "--gravity-initial-efforts", ",".join(f"{value:.12g}" for value in initial_efforts),
        "--gravity-plugin-path", str(gravity_prefix / "lib"),
    ]
    if headless:
        scene_command.append("--headless")

    log_stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    log_file = str(Path("/tmp/manipulator_robot") /
                   f"joint_trajectory_{robot}_{dynamics_backend}_{log_stamp}.csv")
    common_topics = {
        "joint_state_topic": str(config.get("joint_state_topic", "/joint_states")),
        "reference_topic": str(config.get("reference_topic", "/manipulator/trajectory/reference")),
        "target_topic": str(config.get("target_topic", "/manipulator/trajectory/joint_target")),
        "stop_topic": str(config.get("stop_topic", "/manipulator/trajectory/stop")),
        "status_topic": str(config.get("status_topic", "/manipulator/trajectory/status")),
    }
    generator_parameters = [{
        "joint_names": joint_names,
        **common_topics,
    }]
    controller_parameters = [{
        "robot": robot,
        "dynamics_backend": dynamics_backend,
        "robot_description": description,
        "base_link": str(chain["base_link"]),
        "tip_link": str(chain["tip_link"]),
        "joint_names": joint_names,
        "joint_types": joint_types,
        "gazebo_effort_signs": effort_signs,
        "effort_limits": effort_limits,
        "kp": kp,
        "kd": kd,
        "gravity_base": list(gravity),
        "joint_state_topic": common_topics["joint_state_topic"],
        "reference_topic": common_topics["reference_topic"],
        "effort_topic": ros_effort_topic,
        "control_period": float(config.get("control_period", 0.005)),
        "stop_topic": common_topics["stop_topic"],
        "status_topic": common_topics["status_topic"],
        "log_file": log_file,
    }]
    gui_parameters = [{
        "robot": robot,
        "joint_names": joint_names,
        "joint_types": joint_types,
        "lower_limits": lower,
        "upper_limits": upper,
        "initial_positions": initial_positions,
        "joint_state_topic": common_topics["joint_state_topic"],
        "target_topic": common_topics["target_topic"],
        "stop_topic": common_topics["stop_topic"],
        "status_topic": common_topics["status_topic"],
    }]

    actions = [
        ExecuteProcess(
            cmd=scene_command,
            additional_env={"GZ_PARTITION": partition},
            output="screen",
        ),
        Node(
            package="manipulator_gz_joint_state_bridge",
            executable="gazebo_joint_state_bridge",
            name="gazebo_joint_state_bridge",
            parameters=[{
                "gz_topic": f"/world/empty/model/{robot}/joint_state",
                "joint_state_topic": common_topics["joint_state_topic"],
            }],
            additional_env={"GZ_PARTITION": partition},
            output="screen",
        ),
        Node(
            package="manipulator_gz_gravity",
            executable="gravity_effort_bridge",
            name="trajectory_effort_bridge",
            parameters=[{
                "ros_topic": ros_effort_topic,
                "gz_topic": gz_effort_topic,
            }],
            additional_env={"GZ_PARTITION": partition},
            output="screen",
        ),
        Node(
            package="manipulator_joint_trajectory",
            executable="trajectory_generator",
            name="trajectory_generator",
            parameters=generator_parameters,
            output="screen",
        ),
        Node(
            package="manipulator_joint_trajectory",
            executable="controller",
            name="joint_torque_controller",
            prefix=sys.executable,
            parameters=controller_parameters,
            output="screen",
        ),
    ]
    if with_gui:
        actions.append(Node(
            package="manipulator_joint_trajectory",
            executable="gui",
            name="joint_trajectory_gui",
            prefix=sys.executable,
            parameters=gui_parameters,
            output="screen",
        ))
    return actions


def generate_launch_description():
    share = get_package_share_directory("manipulator_joint_trajectory")
    return LaunchDescription([
        DeclareLaunchArgument(
            "config", default_value=str(Path(share) / "config" / "trajectory.yaml"),
            description="Configuración de escena, robots y ganancias articulares"),
        DeclareLaunchArgument("robot", default_value="",
                              description="scara_rrp, ur5e o kinova_gen3"),
        DeclareLaunchArgument("backend", default_value="",
                              description="own o pinocchio; vacío usa dynamics_backend de la configuración"),
        DeclareLaunchArgument("headless", default_value="false",
                              description="Ejecutar Gazebo sin interfaz gráfica"),
        DeclareLaunchArgument("gui", default_value="true",
                              description="Abrir la GUI de control articular"),
        OpaqueFunction(function=_launch_nodes),
    ])
