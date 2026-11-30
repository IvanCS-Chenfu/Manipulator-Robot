from pathlib import Path
import os
import shutil
import sys
import uuid
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = LaunchConfiguration("config")
    headless = LaunchConfiguration("headless")
    gazebo_partition = f"MCI_{uuid.uuid4().hex[:8]}"
    gz_executable = shutil.which("gz")
    gz_python_path = (
        str(Path(gz_executable).resolve().parent.parent / "lib" / "python")
        if gz_executable else ""
    )
    mci_python_path = os.pathsep.join(
        item for item in (gz_python_path, os.environ.get("PYTHONPATH", "")) if item
    )
    def start_scene(context):
        config_path = Path(config.perform(context))
        settings = yaml.safe_load(config_path.read_text(encoding="utf-8"))
        robot = str(settings["robot"])
        command = [sys.executable, "-m", "manipulator_gz_scene.scene", "--config", str(config_path),
                   "--partition", gazebo_partition]
        if headless.perform(context).lower() in {"1", "true", "yes"}:
            command.append("--headless")
        return [
            ExecuteProcess(cmd=command, additional_env={"GZ_PARTITION": gazebo_partition},
                           output="screen"),
            Node(
                package="manipulator_gz_joint_state_bridge",
                executable="gazebo_joint_state_bridge",
                name="gazebo_joint_state_bridge",
                parameters=[{
                    "gz_topic": f"/world/empty/model/{robot}/joint_state",
                    "joint_state_topic": str(settings.get("joint_state_topic", "/joint_states")),
                }],
                additional_env={"GZ_PARTITION": gazebo_partition},
                output="screen",
            ),
        ]
    return LaunchDescription([
        DeclareLaunchArgument(
            "config",
            default_value=str(Path(get_package_share_directory("manipulator_mci")) / "config" / "mci.yaml"),
            description="Robot, objetivo de pose y método MCI",
        ),
        DeclareLaunchArgument(
            "headless",
            default_value="false",
            description="Ejecuta la simulación sin ventanas gráficas",
        ),
        OpaqueFunction(function=start_scene),
        # Espera a que Gazebo cargue el robot y sus dos sistemas.
        TimerAction(period=5.0, actions=[Node(
            package="manipulator_mci",
            executable="mci",
            name="mci",
            prefix=sys.executable,
            parameters=[{"config": config}],
            additional_env={
                "GZ_PARTITION": gazebo_partition,
                "PYTHONPATH": mci_python_path,
            },
            output="screen",
        )]),
    ])
