from pathlib import Path
import sys

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_node(context):
    dynamics_prefix = Path(get_package_prefix("manipulator_dynamics"))
    isolated_mcd_share = dynamics_prefix.parent / "manipulator_mcd" / "share" / "manipulator_mcd"
    merged_mcd_share = dynamics_prefix / "share" / "manipulator_mcd"
    if isolated_mcd_share.is_dir():
        mcd_share = isolated_mcd_share
    elif merged_mcd_share.is_dir():
        mcd_share = merged_mcd_share
    else:
        mcd_share = Path(get_package_share_directory("manipulator_mcd"))
    config_path = Path(LaunchConfiguration("config").perform(context)).resolve()
    config = yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
    robot = config.get("robot")
    chains = config.get("chains", {})
    if robot not in {"scara_rrp", "ur5e", "kinova_gen3"}:
        raise RuntimeError("robot debe ser scara_rrp, ur5e o kinova_gen3")
    if robot not in chains:
        raise RuntimeError(f"Falta la cadena base_link/tip_link para {robot!r}")
    # Se utiliza el mismo expansor Xacro que en MCD, pero no se arranca Gazebo.
    sys.path.insert(0, str(mcd_share))
    from manipulator_mcd.scene import expanded_urdf

    description = expanded_urdf(mcd_share, robot)
    chain = chains[robot]
    parameters = {
        "robot_description": description,
        "base_link": chain["base_link"],
        "tip_link": chain["tip_link"],
        "service_name": config.get("service_name", "/manipulator/compute_dynamics"),
        "gravity_base": config.get("gravity_base", [0.0, 0.0, -9.81]),
    }
    return [Node(
        package="manipulator_dynamics",
        executable="dynamics",
        name="dynamics",
        prefix=sys.executable,
        parameters=[parameters],
        output="screen",
    )]


def generate_launch_description():
    share = get_package_share_directory("manipulator_dynamics")
    return LaunchDescription([
        DeclareLaunchArgument(
            "config",
            default_value=str(Path(share) / "config" / "dynamics.yaml"),
            description="Robot, cadena y servicio de dinámica",
        ),
        OpaqueFunction(function=_launch_node),
    ])
