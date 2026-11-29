from pathlib import Path
import os
import shutil
import sys
import uuid

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mcd_share = Path(get_package_share_directory("manipulator_mcd"))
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
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(mcd_share / "launch" / "mcd.launch.py")),
            launch_arguments={"config": config, "headless": headless, "partition": gazebo_partition}.items(),
        ),
        # Espera a que Gazebo cargue el sistema JointTeleport antes del salto.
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
