"""Let the racket of a UR15 follow /racket_path. The arm itself, real or simulated, runs elsewhere."""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml

VELOCITY_COMMANDS = 1  # ServoCommandType.TWIST


def generate_launch_description():
    here = get_package_share_path('ur15_arm')
    description = get_package_share_path('ur15_with_racket') / 'description'
    servo_settings = yaml.safe_load((here / 'config' / 'servo.yaml').read_text())

    servo = Node(
        package='moveit_servo', executable='servo_node', output='screen',
        parameters=[servo_settings, {
            'use_sim_time': True,
            'robot_description': text_of(description / 'arm.urdf.xacro'),
            'robot_description_semantic': text_of(description / 'arm.srdf.xacro'),
            'robot_description_kinematics.arm.kinematics_solver':
                'kdl_kinematics_plugin/KDLKinematicsPlugin',
        }])
    # Servo ignores all commands until it knows their kind.
    choose_velocity_commands = ExecuteProcess(
        cmd=['ros2', 'service', 'call', '/servo_node/switch_command_type',
             'moveit_msgs/srv/ServoCommandType', f'{{command_type: {VELOCITY_COMMANDS}}}'],
        output='log')
    racket_sensor = Node(
        package='racket_sensor', executable='racket_sensor', output='screen',
        parameters=[str(here / 'config' / 'racket_sensor.yaml'), {'use_sim_time': True}])
    path_follower = Node(
        package='path_follower', executable='path_follower', output='screen',
        parameters=[str(here / 'config' / 'path_follower.yaml'), {'use_sim_time': True}],
        remappings=[('racket_velocity', '/servo_node/delta_twist_cmds')])
    return LaunchDescription([
        servo, choose_velocity_commands, racket_sensor, path_follower])


def text_of(file):
    """Give the text of a description that is written in xacro."""
    return ParameterValue(Command(['xacro ', str(file)]), value_type=str)
