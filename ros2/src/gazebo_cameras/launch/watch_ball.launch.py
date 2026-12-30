"""Return Gazebo serves: from pictures to sight lines, the ball's flight, a hit and the racket's path."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node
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
