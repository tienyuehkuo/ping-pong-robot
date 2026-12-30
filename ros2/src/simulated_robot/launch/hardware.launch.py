"""Stand in for the hardware: a table, a ball, and for each robot a UR15 and two cameras.

All of it is in one Gazebo. Every robot has a ROS network of its own, which gets the pictures of its
cameras, its arm's joints and the time, and may send joint speeds. Nothing here says where the ball is.
"""

from dataclasses import dataclass
from math import pi
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from ping_pong_sim.simulation.gazebo_world import SIDE_CAMERAS, camera_topic, fixed_box, world_sdf

STEP_S = 0.0005
FLOOR_Z_M = -0.76
ARM_FOOT = (-1.6, 0.8, 0.6)  # In the robot's own table frame, as in the description of the arm.
STAND_WIDTH_M = 0.2
ADD_ONS = """
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-python-system-loader-system" name="gz::sim::systems::PythonSystemLoader">
  <module_name>ping_pong_sim.simulation.gazebo_ball</module_name>
</plugin>
"""


@dataclass(frozen=True)
class Robot:
    name: str
    side: int  # Of the table, in Gazebo's axes. x points away from side -1.
    domain: int  # The number of its ROS network.

    @property
    def turn(self):
        """How far its table frame is turned from Gazebo's axes."""
        return 0 if self.side == -1 else pi


ROBOTS = (Robot('robot_1', side=-1, domain=1), Robot('robot_2', side=1, domain=2))


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='1', choices=['1', '2']),
        OpaqueFunction(function=hardware)])


def hardware(context):
    robots = ROBOTS[:int(LaunchConfiguration('robots').perform(context))]
    return [table(robots), clock(), *(part for robot in robots for part in [*arm(robot), cameras(robot)])]


def table(robots):
    world = Path(tempfile.mkdtemp()) / 'table.sdf'
    world.write_text(world_sdf(
        cameras=[index for robot in robots for index in SIDE_CAMERAS[robot.side]],
        step_s=STEP_S, rackets=(), report_touches=True,
        additions=ADD_ONS + ''.join(arm_stand(robot) for robot in robots),
        speed=0))  # As fast as it can, because the ball's add-on keeps time.
    gazebo = get_package_share_path('ros_gz_sim') / 'launch' / 'gz_sim.launch.py'
    return IncludeLaunchDescription(
        str(gazebo), launch_arguments={'gz_args': f'-s -r -v 4 {world}'}.items())


def clock():
    """Give Gazebo's time to what runs inside the arms."""
    return Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='clock', output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])


def arm_stand(robot):
    x, y, top = ARM_FOOT
    size = (STAND_WIDTH_M, STAND_WIDTH_M, top - FLOOR_Z_M)
    place = (-robot.side * x, -robot.side * y, (top + FLOOR_Z_M) / 2)
    return fixed_box(f'{robot.name}_stand', place, size, (0.3, 0.3, 0.32, 1))


def arm(robot):
    """Put the arm into Gazebo, start what runs inside it and connect it to its robot."""
    description = get_package_share_path('ur15_with_racket') / 'description' / 'arm.urdf.xacro'
    controllers = str(get_package_share_path('simulated_robot') / 'config' / 'controllers.yaml')
    described = ParameterValue(Command([
        f'xacro {description} name:={robot.name} simulation_controllers:={controllers} '
        f'simulation_namespace:={robot.name}']), value_type=str)
    return [
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            namespace=robot.name, parameters=[{'robot_description': described}]),
        Node(
            package='ros_gz_sim', executable='create', namespace=robot.name, output='screen',
            arguments=[
                '-topic', 'robot_description', '-name', robot.name, '-Y', str(robot.turn)]),
        Node(
            package='controller_manager', executable='spawner', namespace=robot.name,
            arguments=[
                'joint_state_broadcaster', 'forward_velocity_controller',
                '--param-file', controllers]),
        Node(
            package='simulated_robot', executable='arm_cable', namespace=robot.name,
            output='screen', parameters=[{'robot_domain': robot.domain}])]


def cameras(robot):
    """Give the robot the time and its pictures, as camera_1 and camera_2."""
    topics = [camera_topic(index) for index in SIDE_CAMERAS[robot.side]]
    return Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='cameras', output='screen',
        additional_env={'ROS_DOMAIN_ID': str(robot.domain)},
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            *(f'{topic}@sensor_msgs/msg/Image[gz.msgs.Image' for topic in topics)],
        remappings=[
            (topic, f'/camera_{number}/image_raw') for number, topic in enumerate(topics, 1)])
