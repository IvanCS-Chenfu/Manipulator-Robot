from datetime import datetime
import math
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
from manipulator_core.urdf_graph import forward_kinematics


def _mcd_share() -> Path:
    prefix = Path(get_package_prefix("manipulator_mcd"))
    isolated = prefix.parent / "manipulator_mcd" / "share" / "manipulator_mcd"
    merged = prefix / "share" / "manipulator_mcd"
    return isolated if isolated.is_dir() else merged


def _joint_limits(urdf_xml, joint_names):
    joints = {item.get("name"): item for item in ET.fromstring(urdf_xml).findall("joint")}
    limits = []
    for name in joint_names:
        element = joints.get(name)
        limit = element.find("limit") if element is not None else None
        if limit is None or float(limit.get("effort", "0")) <= 0:
            raise RuntimeError(f"El joint {name!r} no tiene un límite de esfuerzo válido")
        limits.append(float(limit.get("effort")))
    return limits


def _rpy_matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def _start(context):
    share = Path(get_package_share_directory("manipulator_force_control"))
    config_path = Path(LaunchConfiguration("config").perform(context)).resolve()
    config = yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
    robot = LaunchConfiguration("robot").perform(context).strip() or str(config.get("robot", "ur5e"))
    if robot not in config.get("chains", {}):
        raise RuntimeError("robot debe ser scara_rrp, ur5e o kinova_gen3")
    chain = config["chains"][robot]
    mcd_share = _mcd_share()
    sys.path.insert(0, str(mcd_share))
    from manipulator_mcd.scene import expanded_urdf, instrument_force_sensor

    description, sensor_joint, sensor_frame = instrument_force_sensor(
        expanded_urdf(mcd_share, robot), robot)
    if sensor_joint != chain["sensor_joint"] or sensor_frame != chain["sensor_frame_link"]:
        raise RuntimeError(f"La cadena de {robot} no coincide con su sensor instrumentado")
    joint_names = [str(name) for name in chain["joints"]]
    model = RigidBodyDynamics(description, chain["base_link"], chain["tip_link"])
    if tuple(model.joint_names) != tuple(joint_names):
        raise RuntimeError(f"Orden articular incorrecto: esperado {model.joint_names}, recibido {joint_names}")
    initial = dict(zip(joint_names, [float(value) for value in chain["initial_positions"]]))
    tip_pose = forward_kinematics(model.graph, initial)
    tip_point = tip_pose[:3, 3] + tip_pose[:3, :3] @ [float(v) for v in chain["tip_offset"]]
    base_pose = [float(v) for v in chain["base_link_pose"]]
    base_rotation = _rpy_matrix(*base_pose[3:])
    default_target = [
        base_pose[index] + sum(base_rotation[index][j] * tip_point[j] for j in range(3))
        for index in range(3)
    ]
    zeros = dict.fromkeys(joint_names, 0.0)
    gravity = tuple(float(v) for v in config.get("gravity_base", [0, 0, -9.81]))
    initial_effort = model.inverse_dynamics(initial, zeros, zeros, gravity)
    signs = [float(v) for v in chain["gazebo_effort_signs"]]
    if len(signs) != len(joint_names) or any(v not in (-1.0, 1.0) for v in signs):
        raise RuntimeError("gazebo_effort_signs debe contener un signo ±1 por articulación")

    requested_partition = LaunchConfiguration("partition").perform(context).strip()
    partition = requested_partition or f"FORCE_{robot}_{uuid.uuid4().hex[:8]}"
    topics = f"/manipulator/force/{robot}"
    wrench_gz = f"/manipulator/force/{robot}/wrench_gz"
    effort_gz = f"/world/empty/model/{robot}/force/effort"
    runtime = Path(tempfile.gettempdir()) / "manipulator_robot"
    runtime.mkdir(parents=True, exist_ok=True)
    scene_config = dict(config)
    scene_config["robot"] = robot
    scene_config["scene_pose"] = chain["scene_pose"]
    scene_path = runtime / f"force_scene_{robot}_{uuid.uuid4().hex[:8]}.yaml"
    scene_path.write_text(yaml.safe_dump(scene_config, sort_keys=False), encoding="utf-8")
    scene_script = mcd_share.parents[1] / "lib" / "manipulator_mcd" / "scene"
    gravity_prefix = Path(get_package_prefix("manipulator_gz_gravity"))
    teleport_prefix = Path(get_package_prefix("manipulator_gz_teleport"))
    scene_command = [
        sys.executable, str(scene_script), "--config", str(scene_path),
        "--share-dir", str(mcd_share), "--partition", partition,
        "--gravity-effort-topic", effort_gz,
        "--gravity-joints", ",".join(joint_names),
        "--gravity-initial-positions", ",".join(str(v) for v in initial.values()),
        "--gravity-initial-efforts", ",".join(f"{v * s:.12g}" for v, s in zip(initial_effort, signs)),
        "--gravity-plugin-path", str(gravity_prefix / "lib"),
        "--force-torque-sensor-joint", sensor_joint,
        "--force-torque-topic", wrench_gz,
    ]
    if LaunchConfiguration("headless").perform(context).lower() in {"true", "1", "yes"}:
        scene_command.append("--headless")

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    log_path = runtime / f"force_{robot}_{stamp}.csv"
    parameters = {
        "robot": robot, "robot_description": description,
        "base_link": chain["base_link"], "tip_link": chain["tip_link"],
        "sensor_frame_link": sensor_frame, "joint_names": joint_names,
        "gazebo_effort_signs": signs,
        "effort_limits": chain.get("effort_limits", _joint_limits(description, joint_names)),
        "base_link_pose": chain["base_link_pose"], "tip_offset": chain["tip_offset"],
        "sensor_force_sign": float(chain.get("sensor_force_sign", 1.0)),
        "gravity_base": list(gravity), "table_height": float(config["table_height"]),
        "table_bounds": config["table_bounds"], "max_force": float(config["max_force"]),
        "contact_threshold": float(config["contact_threshold"]),
        "contact_loss_threshold": float(config["contact_loss_threshold"]),
        "contact_height_tolerance": float(config["contact_height_tolerance"]),
        "approach_clearance": float(config["approach_clearance"]),
        "seek_speed": float(config["seek_speed"]),
        "position_tolerance": float(config["position_tolerance"]),
        "position_kp": config["position_kp"], "position_kd": config["position_kd"],
        "tangent_kp": config["tangent_kp"], "tangent_kd": config["tangent_kd"],
        "force_kp": float(config["force_kp"]), "force_ki": float(config["force_ki"]),
        "force_integral_limit": float(config["force_integral_limit"]),
        "force_ramp_duration": float(config["force_ramp_duration"]),
        "manual_linear_speed": float(config["manual_linear_speed"]),
        "manual_angular_speed": float(config["manual_angular_speed"]),
        "orientation_kp": ([0.0, 0.0, 0.0] if robot == "scara_rrp" else config["orientation_kp"]),
        "orientation_kd": ([0.0, 0.0, 0.0] if robot == "scara_rrp" else config["orientation_kd"]),
        "control_period": float(config["control_period"]),
        "state_timeout": float(config["state_timeout"]),
        "sensor_timeout": float(config["sensor_timeout"]),
        "log_flush_period": float(config["log_flush_period"]),
        "joint_state_topic": f"{topics}/joint_states",
        "sensor_topic": f"{topics}/wrench", "effort_topic": f"{topics}/effort",
        "target_topic": f"{topics}/target", "jog_topic": f"{topics}/jog",
        "force_command_topic": f"{topics}/force",
        "strategy_topic": f"{topics}/strategy", "line_topic": f"{topics}/line",
        "action_topic": f"{topics}/action", "pose_topic": f"{topics}/pose",
        "status_topic": f"{topics}/status", "log_file": str(log_path),
    }
    actions = [
        ExecuteProcess(cmd=scene_command, additional_env={"GZ_PARTITION": partition}, output="screen"),
        Node(package="manipulator_gz_joint_state_bridge", executable="gazebo_joint_state_bridge",
             name="force_joint_state_bridge", parameters=[{
                 "gz_topic": f"/world/empty/model/{robot}/joint_state",
                 "joint_state_topic": f"{topics}/joint_states",
             }], additional_env={"GZ_PARTITION": partition}, output="screen"),
        Node(package="manipulator_gz_gravity", executable="gravity_effort_bridge",
             name="force_effort_bridge", parameters=[{
                 "ros_topic": f"{topics}/effort", "gz_topic": effort_gz,
             }], additional_env={"GZ_PARTITION": partition}, output="screen"),
        Node(package="manipulator_gz_force_torque_bridge", executable="force_torque_bridge",
             name="force_torque_bridge", parameters=[{
                 "gz_topic": wrench_gz, "ros_topic": f"{topics}/wrench",
                 "frame_id": sensor_frame,
             }], additional_env={"GZ_PARTITION": partition}, output="screen"),
        Node(package="manipulator_force_control", executable="force_controller",
             name="force_controller", prefix=sys.executable,
             parameters=[parameters], output="screen"),
    ]
    if LaunchConfiguration("gui").perform(context).lower() in {"true", "1", "yes"}:
        actions.append(Node(package="manipulator_force_control", executable="force_gui",
            name="force_gui", prefix=sys.executable, parameters=[{
                "robot": robot, "table_height": float(config["table_height"]),
                "table_bounds": config["table_bounds"], "max_force": float(config["max_force"]),
                "jog_topic": f"{topics}/jog",
                "default_target_xy": default_target[:2],
                "target_topic": f"{topics}/target", "force_topic": f"{topics}/force",
                "strategy_topic": f"{topics}/strategy", "line_topic": f"{topics}/line",
                "action_topic": f"{topics}/action", "pose_topic": f"{topics}/pose",
                "status_topic": f"{topics}/status", "log_file": str(log_path),
            }], output="screen"))
    return actions


def generate_launch_description():
    share = Path(get_package_share_directory("manipulator_force_control"))
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=str(share / "config" / "force_control.yaml")),
        DeclareLaunchArgument("robot", default_value="", description="scara_rrp, ur5e o kinova_gen3"),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("partition", default_value="", description="Partición Gazebo; vacía genera una exclusiva"),
        OpaqueFunction(function=_start),
    ])
