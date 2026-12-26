"""Watch Gazebo serves with both cameras: pictures in, sight lines out, all on the console."""

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    calibration = PathJoinSubstitution(
        [FindPackageShare('gazebo_cameras'), 'config', 'cameras.yaml']
    )
    observers = [
        ComposableNode(
            package='ball_observer',
            plugin='ball_observer::BallObserverNode',
            name='ball_observer',
            namespace=camera,
            parameters=[calibration],
        )
        for camera in ('/camera_1', '/camera_2')
    ]
    return LaunchDescription(
        [
            # One process for both observers, with a thread for each.
            ComposableNodeContainer(
                name='observers',
                namespace='',
                package='rclcpp_components',
                executable='component_container',
                arguments=['--executor-type', 'multi-threaded'],
                composable_node_descriptions=observers,
                output='screen',
            ),
            # Open to every address, because in Docker the page comes from outside.
            Node(
                package='console',
                executable='console',
                parameters=[{'host': '0.0.0.0'}],
                output='screen',
            ),
            Node(package='gazebo_cameras', executable='gazebo_cameras', output='screen'),
        ]
    )
