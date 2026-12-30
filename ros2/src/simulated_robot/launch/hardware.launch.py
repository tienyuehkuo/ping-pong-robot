"""Stand in for the hardware: a table, a ball, two cameras and a UR15 in one Gazebo.

ROS gets the pictures, the arm's joints and the time, and may send joint speeds. Nothing here says
where the ball is.
"""

from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch_ros.actions import Node

from ping_pong_sim.simulation.gazebo_world import SIDE_CAMERAS, camera_topic, fixed_box, world_sdf

SIDE = -1  # On this side, Gazebo's axes are the robot's own table frame.
STEP_S = 0.0005
FLOOR_Z_M = -0.76
ARM_FOOT = (-1.6, 0.8, 0.6)  # As in the description of the arm.
STAND_WIDTH_M = 0.2
ADD_ONS = """
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-python-system-loader-system" name="gz::sim::systems::PythonSystemLoader">
  <module_name>ping_pong_sim.simulation.gazebo_ball</module_name>
</plugin>
"""


def generate_launch_description():
    return LaunchDescription([table_and_arm(), cameras()])


def table_and_arm():
    world = Path(tempfile.mkdtemp()) / 'table.sdf'
    world.write_text(world_sdf(
        cameras=SIDE_CAMERAS[SIDE], step_s=STEP_S, rackets=(), additions=ADD_ONS + arm_stand(),
        report_touches=True, speed=0))  # As fast as it can, because the ball's add-on keeps time.
    return IncludeLaunchDescription(
        str(get_package_share_path('ur_simulation_gz') / 'launch' / 'ur_sim_control.launch.py'),
        launch_arguments={
            'ur_type': 'ur15',
            'description_file': str(
                get_package_share_path('ur15_with_racket') / 'description' / 'arm.urdf.xacro'),
            'initial_joint_controller': 'forward_velocity_controller',
            'world_file': str(world),
            'launch_rviz': 'false',
            'gazebo_gui': 'false',
        }.items())


def arm_stand():
    x, y, top = ARM_FOOT
    size = (STAND_WIDTH_M, STAND_WIDTH_M, top - FLOOR_Z_M)
    return fixed_box('arm_stand', (x, y, (top + FLOOR_Z_M) / 2), size, (0.3, 0.3, 0.32, 1))


def cameras():
    """Pass Gazebo's pictures on to ROS, as camera_1 and camera_2."""
    topics = [camera_topic(index) for index in SIDE_CAMERAS[SIDE]]
    return Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='cameras', output='screen',
        arguments=[f'{topic}@sensor_msgs/msg/Image[gz.msgs.Image' for topic in topics],
        remappings=[
            (topic, f'/camera_{number}/image_raw') for number, topic in enumerate(topics, 1)])
