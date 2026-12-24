from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    gazebo = Path(get_package_share_directory('gazebo_ros'))/'launch/gazebo.launch.py'
    world = Path(get_package_share_directory('exitnav'))/'worlds/exitnav.world'
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gazebo)),
                                 launch_arguments={'world': str(world)}.items()),
        *[Node(package='exitnav',executable=exe,parameters=[{'use_sim_time':True}],
               output='screen') for exe in ('navigate','crossing','escort')]
    ])
