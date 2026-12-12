"""Nav2 on the traversability grid (config/params_trav.yaml), plus its base frame: `nav_base`,
the middle of the rear axle, 0.535 m behind chassis_link (forward kinematics of base_link.xacro,
both sides: -0.535 / -0.534 m)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

PARAMS = '/workspace/src/app_nav2/config/params_trav.yaml'


def generate_launch_description():
    return LaunchDescription([
        Node(package='tf2_ros', executable='static_transform_publisher', name='nav_base_tf',
             arguments=['--x', '-0.535', '--frame-id', 'chassis_link', '--child-frame-id', 'nav_base']),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('app_nav2'), 'launch', 'navigation.launch.py')),
            launch_arguments={'use_sim_time': 'false', 'params_file': PARAMS}.items()),
    ])
