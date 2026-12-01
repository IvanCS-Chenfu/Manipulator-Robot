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


def _find_mcd_share() -> Path:
    prefix = Path(get_package_prefix("manipulator_mcd"))
    isolated = prefix.parent / "manipulator_mcd" / "share" / "manipulator_mcd"
    merged = prefix / "share" / "manipulator_mcd"
    if isolated.is_dir():
        return isolated
    if merged.is_dir():
        return merged
    return Path(get_package_share_directory("manipulator_mcd"))


def _joint_description(urdf_xml: str, names: list[str]):
    by_name = {item.get("name"): item for item in ET.fromstring(urdf_xml).findall("joint")}
    kinds, lower, upper, efforts = [], [], [], []
    for name in names:
        joint = by_name.get(name)
        if joint is None:
            raise RuntimeError(f"No se encuentra el joint {name!r} en el URDF expandido")
        limit = joint.find("limit")
        if limit is None:
            raise RuntimeError(f"El joint {name!r} no declara límites de posición/esfuerzo")
        effort = float(limit.get("effort", "nan"))
        kind = joint.get("type", "")
        lo, hi = ((-3.141592653589793, 3.141592653589793) if kind == "continuous" else
                  (float(limit.get("lower", "nan")), float(limit.get("upper", "nan"))))
        if not (lo < hi and effort > 0.0):
            raise RuntimeError(f"Límites inválidos en {name!r}")
        kinds.append(kind)
        lower.append(lo)
        upper.append(hi)
        efforts.append(effort)
    return kinds, lower, upper, efforts


def _start(context):
    trajectory_share = Path(get_package_share_directory("manipulator_cartesian_control"))
    cartesian_share = Path(get_package_share_directory("manipulator_cartesian_control"))
    trajectory_config_path = Path(
        LaunchConfiguration("trajectory_config").perform(context)).resolve()
    cartesian_config_path = Path(
        LaunchConfiguration("cartesian_config").perform(context)).resolve()
    trajectory_config = yaml.safe_load(trajectory_config_path.read_text(encoding="utf-8")) or {}
    cartesian_config = yaml.safe_load(cartesian_config_path.read_text(encoding="utf-8")) or {}
    requested_robot = LaunchConfiguration("robot").perform(context).strip()
    robot = requested_robot or str(trajectory_config.get("robot", "ur5e"))
    chains = trajectory_config.get("chains", {})
    if robot not in chains or robot not in {"scara_rrp", "ur5e", "kinova_gen3"}:
        raise RuntimeError("robot debe ser scara_rrp, ur5e o kinova_gen3 y tener una cadena configurada")
    chain = chains[robot]
    joint_names = [str(name) for name in chain["joints"]]
    initial_positions = [float(value) for value in chain["initial_positions"]]
    effort_signs = [float(value) for value in chain["gazebo_effort_signs"]]
    kp = [float(value) for value in chain["kp"]]
    kd = [float(value) for value in chain["kd"]]
    dof = len(joint_names)
    if not dof or any(len(values) != dof for values in
                      (initial_positions, effort_signs, kp, kd)):
        raise RuntimeError(f"La cadena de {robot} debe declarar una configuración por joint")
    if any(value not in (-1.0, 1.0) for value in effort_signs):
        raise RuntimeError("gazebo_effort_signs solo admite +1 o -1")

    mcd_share = _find_mcd_share()
    sys.path.insert(0, str(mcd_share))
    from manipulator_mcd.scene import expanded_urdf
    description = expanded_urdf(mcd_share, robot)
    model = RigidBodyDynamics(description, str(chain["base_link"]), str(chain["tip_link"]))
    if tuple(model.joint_names) != tuple(joint_names):
        raise RuntimeError(f"El orden de joints de {robot} no coincide con el URDF: {model.joint_names}")
    joint_types, lower, upper, effort_limits = _joint_description(description, joint_names)
    zeros = {name: 0.0 for name in joint_names}
    q0 = dict(zip(joint_names, initial_positions))
    gravity = tuple(float(value) for value in trajectory_config.get("gravity_base", [0.0, 0.0, -9.81]))
    initial_torque = model.compute(q0, zeros, zeros, gravity).torque
    initial_efforts = [float(tau) * sign for tau, sign in zip(initial_torque, effort_signs)]

    partition = f"CART_{robot}_{uuid.uuid4().hex[:8]}"
    headless = LaunchConfiguration("headless").perform(context).lower() in {"1", "true", "yes"}
    with_gui = LaunchConfiguration("gui").perform(context).lower() in {"1", "true", "yes"}
    gravity_prefix = Path(get_package_prefix("manipulator_gz_gravity"))
    gz_effort_topic = f"/world/empty/model/{robot}/trajectory/effort"
    scene_config = dict(trajectory_config)
    scene_config["robot"] = robot
    runtime_dir = Path(tempfile.gettempdir()) / "manipulator_robot"
    runtime_dir.mkdir(parents=True, exist_ok=True)
    scene_config_path = runtime_dir / f"cartesian_scene_{robot}_{uuid.uuid4().hex[:8]}.yaml"
    scene_config_path.write_text(yaml.safe_dump(scene_config, sort_keys=False), encoding="utf-8")
    scene_script = mcd_share.parents[1] / "lib" / "manipulator_mcd" / "scene"
    scene_command = [
        sys.executable, str(scene_script), "--config", str(scene_config_path),
        "--share-dir", str(mcd_share), "--partition", partition,
        "--gravity-effort-topic", gz_effort_topic,
        "--gravity-joints", ",".join(joint_names),
        "--gravity-initial-positions", ",".join(str(value) for value in initial_positions),
        "--gravity-initial-efforts", ",".join(f"{value:.12g}" for value in initial_efforts),
        "--gravity-plugin-path", str(gravity_prefix / "lib"),
    ]
    if headless:
        scene_command.append("--headless")

    # Cada instancia tiene tópicos ROS propios para aislar este Trabajo Final,
    # 8.1 y 8.2, y evitar mezclar estados, referencias o esfuerzos.
    # simultáneamente sin mezclar estados, referencias o vectores de torques.
    topic_root = f"/manipulator/final_cartesian_control/{robot}"
    common = {
        "joint_state_topic": f"{topic_root}/joint_states",
        "reference_topic": f"{topic_root}/reference",
        "stop_topic": f"{topic_root}/stop",
        "status_topic": f"{topic_root}/status",
    }
    effort_topic = f"{topic_root}/effort"
    target_topic = f"{topic_root}/target"
    current_pose_topic = f"{topic_root}/current_pose"
    log_stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    controller_log = runtime_dir / f"cartesian_joint_control_{robot}_{log_stamp}.csv"
    cartesian_log = runtime_dir / f"cartesian_trajectory_{robot}_{log_stamp}.csv"
    controller_parameters = [{
        "robot": robot,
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
        "joint_state_topic": common["joint_state_topic"],
        "reference_topic": common["reference_topic"],
        "effort_topic": effort_topic,
        "control_period": float(trajectory_config.get("control_period", 0.005)),
        "stop_topic": common["stop_topic"],
        "status_topic": common["status_topic"],
        "log_file": str(controller_log),
    }]
    planner_parameters = [{
        **cartesian_config,
        "robot": robot,
        "robot_description": description,
        "base_link": str(chain["base_link"]),
        "tip_link": str(chain["tip_link"]),
        "joint_names": joint_names,
        "joint_types": joint_types,
        "joint_state_topic": common["joint_state_topic"],
        "target_topic": target_topic,
        "current_pose_topic": current_pose_topic,
        "reference_topic": common["reference_topic"],
        "stop_topic": common["stop_topic"],
        "status_topic": common["status_topic"],
        "control_period": float(trajectory_config.get("control_period", 0.005)),
        "log_file": str(cartesian_log),
    }]
    gui_parameters = [{
        "robot": robot,
        "default_points": int(cartesian_config.get("default_points", 101)),
        "minimum_points": int(cartesian_config.get("minimum_points", 2)),
        "maximum_points": int(cartesian_config.get("maximum_points", 1001)),
        "target_topic": target_topic,
        "current_pose_topic": current_pose_topic,
        "stop_topic": common["stop_topic"],
        "status_topic": common["status_topic"],
    }]
    return [
        ExecuteProcess(cmd=scene_command, additional_env={"GZ_PARTITION": partition}, output="screen"),
        Node(
            package="manipulator_gz_joint_state_bridge",
            executable="gazebo_joint_state_bridge",
            name="gazebo_joint_state_bridge",
            parameters=[{
                "gz_topic": f"/world/empty/model/{robot}/joint_state",
                "joint_state_topic": common["joint_state_topic"],
            }],
            additional_env={"GZ_PARTITION": partition}, output="screen",
        ),
        Node(
            package="manipulator_gz_gravity",
            executable="gravity_effort_bridge",
            name="trajectory_effort_bridge",
            parameters=[{"ros_topic": effort_topic, "gz_topic": gz_effort_topic}],
            additional_env={"GZ_PARTITION": partition}, output="screen",
        ),
        Node(
            package="manipulator_cartesian_control", executable="torque_controller",
            name="joint_torque_controller", prefix=sys.executable,
            parameters=controller_parameters, output="screen",
        ),
        Node(
            package="manipulator_cartesian_control", executable="cartesian_planner",
            name="final_cartesian_trajectory_planner", prefix=sys.executable,
            parameters=planner_parameters, output="screen",
        ),
        *([Node(
            package="manipulator_cartesian_control", executable="cartesian_gui",
            name="final_cartesian_gui", prefix=sys.executable,
            parameters=gui_parameters, output="screen",
        )] if with_gui else []),
    ]


def generate_launch_description():
    trajectory_share = Path(get_package_share_directory("manipulator_cartesian_control"))
    cartesian_share = Path(get_package_share_directory("manipulator_cartesian_control"))
    return LaunchDescription([
        DeclareLaunchArgument(
            "trajectory_config",
            default_value=str(trajectory_share / "config" / "trajectory.yaml"),
            description="Configuración dinámica/articular compartida con 8.1"),
        DeclareLaunchArgument(
            "cartesian_config", default_value=str(cartesian_share / "config" / "cartesian.yaml"),
            description="Tolerancias del MCI, continuidad, singularidades y límites de N"),
        DeclareLaunchArgument("robot", default_value="", description="scara_rrp, ur5e o kinova_gen3"),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("gui", default_value="true"),
        OpaqueFunction(function=_start),
    ])
