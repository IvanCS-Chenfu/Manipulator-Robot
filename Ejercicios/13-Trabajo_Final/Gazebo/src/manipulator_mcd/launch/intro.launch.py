from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_prefix, get_package_share_directory
import os
import sys

def generate_launch_description():
    prefix = get_package_prefix('manipulator_mcd')
    share = get_package_share_directory('manipulator_mcd')
    exe = os.path.join(prefix, 'lib', 'manipulator_mcd', 'scene')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(share, 'config', 'robot.yaml')),
        ExecuteProcess(cmd=[sys.executable, exe, '--config', LaunchConfiguration('config')], output='screen')
    ])
