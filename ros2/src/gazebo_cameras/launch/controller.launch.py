"""The controller: from pictures to sight lines, the ball's flight, a hit and the racket's path."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node, SetParameter
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    settings = PathJoinSubstitution([FindPackageShare('gazebo_cameras'), 'config'])
    observers = [
        ComposableNode(
            package='ball_observer',
            plugin='ball_observer::BallObserverNode',
            name=f'{camera}_observer',
            parameters=[PathJoinSubstitution([settings, 'cameras.yaml'])],
        )
        for camera in ('camera_1', 'camera_2')
    ]
    estimator = ComposableNode(
        package='flight_estimator',
        plugin='flight_estimator::FlightEstimatorNode',
        name='flight_estimator',
        parameters=[
            PathJoinSubstitution([settings, 'physics.yaml']),
            PathJoinSubstitution([settings, 'flight_estimator.yaml']),
        ],
    )
    planner = ComposableNode(
        package='hit_planner',
        plugin='hit_planner::HitPlannerNode',
        name='hit_planner',
        condition=IfCondition(LaunchConfiguration('hit_balls')),
        parameters=[
            PathJoinSubstitution([settings, 'physics.yaml']),
            PathJoinSubstitution([settings, 'hit_planner.yaml']),
        ],
    )
    racket = ComposableNode(
        package='racket_path',
        plugin='racket_path::RacketPathPlannerNode',
        name='racket_path_planner',
        parameters=[PathJoinSubstitution([settings, 'racket_path_planner.yaml'])],
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='false',
                description='Whether the time comes from a simulation, on /clock.',
            ),
            DeclareLaunchArgument(
                'hit_balls',
                default_value='true',
                description='If false, the ball is only watched and the racket stays at home.',
            ),
            SetParameter(
                'use_sim_time', ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
            ),
            # One process for the whole controller, with a thread for each node.
            ComposableNodeContainer(
                name='controller',
                namespace='',
                package='rclcpp_components',
                executable='component_container',
                arguments=['--executor-type', 'multi-threaded'],
                composable_node_descriptions=[*observers, estimator, planner, racket],
                output='screen',
            ),
            # Open to every address, because in Docker the page comes from outside.
            Node(
                package='console',
                executable='console',
                parameters=[{'host': '0.0.0.0'}],
                output='screen',
            ),
        ]
    )
