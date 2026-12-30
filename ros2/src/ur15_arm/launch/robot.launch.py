"""Everything that runs on the robot's own computer: the controller and the arm's side.

The hardware runs elsewhere. For now that is the simulation, so the time comes from there too.
"""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    controller = get_package_share_path('gazebo_cameras') / 'launch' / 'controller.launch.py'
    arm = get_package_share_path('ur15_arm') / 'launch' / 'arm.launch.py'
    return LaunchDescription([
        DeclareLaunchArgument(
            'hit_balls', default_value='false',
            description='If false, the ball is only watched and the arm stays at home.'),
        IncludeLaunchDescription(str(controller), launch_arguments={
            'use_sim_time': 'true',
            'hit_balls': LaunchConfiguration('hit_balls'),
        }.items()),
        IncludeLaunchDescription(str(arm)),
    ])
