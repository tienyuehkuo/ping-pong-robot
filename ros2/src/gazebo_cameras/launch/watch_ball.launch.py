"""Watch Gazebo serves: from pictures to sight lines to the ball's flight, all on the console."""

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    settings = PathJoinSubstitution([FindPackageShare('gazebo_cameras'), 'config'])
    observers = [
        ComposableNode(
            package='ball_observer',
            plugin='ball_observer::BallObserverNode',
            name='ball_observer',
            namespace=camera,
            parameters=[PathJoinSubstitution([settings, 'cameras.yaml'])],
        )
        for camera in ('/camera_1', '/camera_2')
    ]
    estimator = ComposableNode(
        package='flight_estimator',
        plugin='flight_estimator::FlightEstimatorNode',
        name='flight_estimator',
        parameters=[PathJoinSubstitution([settings, 'flight_estimator.yaml'])],
    )
    return LaunchDescription(
        [
            # One process for the whole controller, with a thread for each node.
            ComposableNodeContainer(
                name='controller',
                namespace='',
                package='rclcpp_components',
                executable='component_container',
                arguments=['--executor-type', 'multi-threaded'],
                composable_node_descriptions=[*observers, estimator],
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
