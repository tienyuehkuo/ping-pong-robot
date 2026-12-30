"""Check the cable between a simulated arm and its robot, from both ends."""

from contextlib import contextmanager
import os
import subprocess
import time

from ament_index_python.packages import get_package_prefix
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

COMMANDS = 'forward_velocity_controller/commands'
KEPT = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
SIMULATION, ROBOT, OTHER_ROBOT = 61, 62, 63  # The numbers of the networks.


@contextmanager
def node_on(domain, namespace=''):
    context = Context()
    rclpy.init(context=context, domain_id=domain)
    node = rclpy.create_node('tester', context=context, namespace=namespace)
    node.listener = SingleThreadedExecutor(context=context)
    node.listener.add_node(node)
    yield node
    node.destroy_node()
    rclpy.shutdown(context=context)


@pytest.fixture
def cable():
    program = f'{get_package_prefix("simulated_robot")}/lib/simulated_robot/arm_cable'
    settings = ['--ros-args', '-r', '__ns:=/robot_1', '-p', f'robot_domain:={ROBOT}']
    environment = {**os.environ, 'ROS_DOMAIN_ID': str(SIMULATION)}
    running = subprocess.Popen([program, *settings], env=environment)
    yield running
    running.terminate()
    assert running.wait(5) is not None


def wait_for(nodes, condition, limit_s=10):
    end = time.monotonic() + limit_s
    while not condition():
        assert time.monotonic() < end, 'waited too long'
        for node in nodes:
            node.listener.spin_once(timeout_sec=0.01)


def test_measurements_reach_only_their_own_robot(cable):
    with (
        node_on(SIMULATION, 'robot_1') as arm,
        node_on(ROBOT) as robot,
        node_on(OTHER_ROBOT) as other,
    ):
        sender = arm.create_publisher(JointState, 'joint_states', 1)
        heard, overheard = [], []
        robot.create_subscription(JointState, '/joint_states', heard.append, 10)
        other.create_subscription(JointState, '/joint_states', overheard.append, 10)
        sent = JointState(name=['elbow_joint'], position=[1.5], velocity=[0.5])
        sent.header.stamp.sec = 7

        def arrived():
            sender.publish(sent)
            return heard

        wait_for([robot, other], arrived)
        assert heard[0] == sent
        assert not overheard


def test_the_description_is_there_for_a_robot_that_starts_later(cable):
    with node_on(SIMULATION, 'robot_1') as arm, node_on(ROBOT) as robot:
        sender = arm.create_publisher(String, 'robot_description', KEPT)
        sender.publish(String(data='an arm'))
        wait_for([arm], lambda: sender.get_subscription_count() == 1)
        time.sleep(0.5)
        heard = []
        robot.create_subscription(String, '/robot_description', heard.append, KEPT)
        wait_for([robot], lambda: heard)
        assert heard[0].data == 'an arm'


def test_joint_speeds_go_to_the_arm(cable):
    with node_on(SIMULATION, 'robot_1') as arm, node_on(ROBOT) as robot:
        sender = robot.create_publisher(Float64MultiArray, f'/{COMMANDS}', 1)
        heard = []
        arm.create_subscription(Float64MultiArray, COMMANDS, heard.append, 10)
        sent = Float64MultiArray(data=[0.1, 0.2, 0.3, 0.4, 0.5, 0.6])

        def arrived():
            sender.publish(sent)
            return heard

        wait_for([arm], arrived)
        assert heard[0].data == sent.data
