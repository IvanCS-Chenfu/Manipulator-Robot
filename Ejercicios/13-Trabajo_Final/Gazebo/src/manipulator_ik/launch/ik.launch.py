from pathlib import Path
import sys
import uuid
import os
import shutil

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _start(context):
    config_path = Path(LaunchConfiguration("config").perform(context)).resolve()
    config = yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
    robot = str(config.get("robot", ""))
    chains = config.get("chains", {})
    if robot not in {"scara_rrp", "ur5e", "kinova_gen3"} or robot not in chains:
        raise RuntimeError("El YAML debe seleccionar scara_rrp, ur5e o kinova_gen3 y definir su cadena")
    selected = chains[robot]
    mcd_share = Path(get_package_share_directory("manipulator_mcd"))
    mcd_prefix = Path(get_package_prefix("manipulator_mcd"))
    plugin_prefix = Path(get_package_prefix("manipulator_gz_teleport"))
    gz_executable = shutil.which("gz")
    gz_python_path = (
        str(Path(gz_executable).resolve().parent.parent / "lib" / "python") if gz_executable else ""
    )
    gz_pythonpath = os.pathsep.join(
        item for item in (gz_python_path, os.environ.get("PYTHONPATH", "")) if item
    )
    sys.path.insert(0, str(mcd_share))
    from manipulator_mcd.scene import expanded_urdf
    description = expanded_urdf(mcd_share, robot)

    requested_partition = LaunchConfiguration("partition").perform(context).strip()
    partition = requested_partition or f"TFIK_{robot}_{uuid.uuid4().hex[:8]}"
    headless = LaunchConfiguration("headless").perform(context).lower() in {"1", "true", "yes"}
    scene_cmd = [sys.executable, str(mcd_prefix / "lib" / "manipulator_mcd" / "scene"),
                 "--config", str(config_path), "--partition", partition]
    if headless:
        scene_cmd.append("--headless")
    state_topic = str(config.get("joint_state_topic", "/joint_states"))
    mcd_params = {
        "robot_description": description,
        "base_link": selected["base_link"],
        "tip_link": selected["tip_link"],
        "dh_convention": "dh1",
        "joint_state_topic": state_topic,
        "marker_topic": "/mcd/frames",
        "frame_id": "mcd_world",
        "base_pose": config.get("base_pose", [0.0] * 6),
        "axis_length": 0.12,
    }
    ik_params = {
        key: config[key] for key in (
            "max_iterations", "position_tolerance", "orientation_tolerance", "damping",
            "orientation_scale", "max_step", "verification_timeout", "initial_state_timeout",
        ) if key in config
    }
    ik_params.update({
        "robot": robot,
        "robot_description": description,
        "base_link": selected["base_link"],
        "tip_link": selected["tip_link"],
        "target_pose": config.get("target_pose", [0.0] * 6),
        "joint_state_topic": state_topic,
    })
    actions = [
        ExecuteProcess(cmd=scene_cmd, output="screen"),
        Node(
            package="manipulator_gz_joint_state_bridge",
            executable="gazebo_joint_state_bridge",
            name="gazebo_joint_state_bridge",
            parameters=[{
                "gz_topic": f"/world/empty/model/{robot}/joint_state",
                "joint_state_topic": state_topic,
            }],
            additional_env={"GZ_PARTITION": partition}, output="screen",
        ),
        Node(
            package="manipulator_mcd", executable="mcd_frames", name="mcd_frames",
            prefix=sys.executable, parameters=[mcd_params], output="screen",
        ),
        Node(
            package="manipulator_jacobian", executable="jacobian", name="jacobian",
            prefix=sys.executable,
            parameters=[{
                "robot_description": description,
                "base_link": selected["base_link"],
                "tip_link": selected["tip_link"],
                "joint_state_topic": state_topic,
                "jacobian_topic": "/manipulator/jacobian",
            }],
            output="screen",
        ),
        Node(
            package="manipulator_ik", executable="inverse_kinematics",
            name="urdf_inverse_kinematics", prefix=sys.executable,
            parameters=[ik_params],
            additional_env={
                "GZ_PARTITION": partition,
                "GZ_SIM_SYSTEM_PLUGIN_PATH": str(plugin_prefix / "lib"),
                "PYTHONPATH": gz_pythonpath,
            },
            output="screen",
        ),
    ]
    if not headless:
        actions.append(Node(
            package="tf2_ros", executable="static_transform_publisher",
            name="mcd_world_frame", arguments=["--frame-id", "world", "--child-frame-id", "mcd_world"],
            output="screen",
        ))
        actions.append(Node(
            package="rviz2", executable="rviz2",
            arguments=["-d", str(mcd_share / "rviz" / "mcd_frames.rviz")],
            output="screen",
        ))
    return actions


def generate_launch_description():
    default_config = Path(get_package_share_directory("manipulator_ik")) / "config" / "ik.yaml"
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=str(default_config), description="Robot y pose objetivo"),
        DeclareLaunchArgument("headless", default_value="false", description="Ejecutar sin ventanas gráficas"),
        DeclareLaunchArgument("partition", default_value="", description="Partición Gazebo; vacía crea una exclusiva"),
        OpaqueFunction(function=_start),
    ])
