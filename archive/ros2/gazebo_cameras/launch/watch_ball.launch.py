"""Return Gazebo serves with the controller and a free racket."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    truth_file = ParameterValue(LaunchConfiguration('truth_file'), value_type=str)
    return LaunchDescription(
        [
            DeclareLaunchArgument('side', default_value='1', description='1 or -1'),
            DeclareLaunchArgument('robots', default_value='1', description='1, or 2 to rally'),
            DeclareLaunchArgument(
                'truth_file',
                default_value='',
                description='Save here what really happened in each serve, only for scoring.',
            ),
            IncludeLaunchDescription(
                PathJoinSubstitution(
                    [FindPackageShare('gazebo_cameras'), 'launch', 'controller.launch.py']
                )
            ),
            Node(
                package='gazebo_cameras',
                executable='gazebo_cameras',
                parameters=[
                    {
                        'truth_file': truth_file,
                        'side': ParameterValue(LaunchConfiguration('side'), value_type=int),
                        'robots': ParameterValue(LaunchConfiguration('robots'), value_type=int),
                    }
                ],
                output='screen',
            ),
        ]
    )
