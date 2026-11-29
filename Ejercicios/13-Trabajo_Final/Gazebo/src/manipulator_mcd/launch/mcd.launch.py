from pathlib import Path
import sys
import uuid

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_nodes(context):
    share = Path(get_package_share_directory("manipulator_mcd"))
    prefix = Path(get_package_prefix("manipulator_mcd"))
    config_path = Path(LaunchConfiguration("config").perform(context)).resolve()
    config = yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
    robot = config.get("robot")
    chains = config.get("chains", {})
    if robot not in {"scara_rrp", "ur5e", "kinova_gen3"}:
        raise RuntimeError("robot debe ser scara_rrp, ur5e o kinova_gen3")
    if robot not in chains:
        raise RuntimeError(f"Falta la selección base_link/tip_link para {robot!r} en mcd.yaml")

    # Se expande el Xacro con el mismo código incluido en el paquete.
    sys.path.insert(0, str(share))
    from manipulator_mcd.scene import expanded_urdf

    description = expanded_urdf(share, robot)
    selected_chain = chains[robot]
    requested_partition = LaunchConfiguration("partition").perform(context).strip()
    gazebo_partition = requested_partition or f"MCD_{robot}_{uuid.uuid4().hex[:8]}"
    headless = LaunchConfiguration("headless").perform(context).lower() in {"1", "true", "yes"}
    mcd_parameters = {
        "robot_description": description,
        "base_link": selected_chain["base_link"],
        "tip_link": selected_chain["tip_link"],
        "dh_convention": config.get("dh_convention", "dh1"),
        "joint_state_topic": config.get("joint_state_topic", "/joint_states"),
        "marker_topic": config.get("marker_topic", "/mcd/frames"),
        "frame_id": config.get("frame_id", "mcd_world"),
        "base_pose": config.get("base_pose", [0.0] * 6),
        "axis_length": config.get("axis_length", 0.12),
    }
    scene_executable = prefix / "lib" / "manipulator_mcd" / "scene"
    scene_command = [
        sys.executable, str(scene_executable), "--config", str(config_path),
        "--partition", gazebo_partition,
    ]
    if headless:
        scene_command.append("--headless")
    actions = [
        ExecuteProcess(
            cmd=scene_command,
            output="screen",
        ),
        Node(
            package="manipulator_gz_joint_state_bridge",
            executable="gazebo_joint_state_bridge",
            name="gazebo_joint_state_bridge",
            parameters=[{
                "gz_topic": f"/world/empty/model/{robot}/joint_state",
                "joint_state_topic": config.get("joint_state_topic", "/joint_states"),
            }],
            additional_env={"GZ_PARTITION": gazebo_partition},
            output="screen",
        ),
        Node(
            package="manipulator_mcd",
            executable="mcd_frames",
            name="mcd_frames",
            prefix=sys.executable,
            output="screen",
            parameters=[mcd_parameters],
        ),
        Node(
            package="manipulator_jacobian",
            executable="jacobian",
            name="jacobian",
            prefix=sys.executable,
            output="screen",
            parameters=[{
                "robot_description": description,
                "base_link": selected_chain["base_link"],
                "tip_link": selected_chain["tip_link"],
                "joint_state_topic": config.get("joint_state_topic", "/joint_states"),
                "jacobian_topic": config.get("jacobian_topic", "/manipulator/jacobian"),
            }],
        ),
    ]
    if not headless:
        # Marco fijo auxiliar de visualización. Es identidad y no procede del URDF;
        # RViz recibe la geometría articular únicamente como MarkerArray del MCD.
        actions.append(Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="mcd_world_frame",
            arguments=[
                "--frame-id", "world",
                "--child-frame-id", str(config.get("frame_id", "mcd_world")),
            ],
            output="screen",
        ))
        actions.append(Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2_mcd",
            arguments=["-d", str(share / "rviz" / "mcd_frames.rviz")],
            output="screen",
        ))
    return actions


def generate_launch_description():
    share = get_package_share_directory("manipulator_mcd")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config",
                default_value=str(Path(share) / "config" / "mcd.yaml"),
                description="Robot, cadena base-efector y parámetros de visualización del MCD",
            ),
            DeclareLaunchArgument(
                "headless",
                default_value="false",
                description="Ejecutar solo el servidor Gazebo, sin GUI ni RViz (útil en servidores)",
            ),
            DeclareLaunchArgument(
                "partition",
                default_value="",
                description="Partición Gazebo; vacía genera una partición exclusiva para esta ejecución",
            ),
            OpaqueFunction(function=_launch_nodes),
        ]
    )
