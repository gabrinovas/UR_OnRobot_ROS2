# Copyright 2026 Tony Le, Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Start a simulated cell with a bare flange and check that only the arm is there."""

import time
import unittest

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
import launch_testing.markers
from onrobot_description.config_loader import package_file
import pytest
import rclpy
from sensor_msgs.msg import JointState
from ur_onrobot_description.description_command import no_gripper

WAIT_S = 30.0
ARM_JOINTS = {'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_1_joint',
              'wrist_2_joint', 'wrist_3_joint'}


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            package_file('ur_onrobot_control', 'launch', 'ur_onrobot_bringup.launch.py')),
        launch_arguments={
            'use_fake_hardware': 'true',
            'ur_type': 'ur5e',
            'onrobot_type': no_gripper(),
            'cell': 'basic',
            'launch_rviz': 'false',
        }.items())
    return LaunchDescription([bringup, launch_testing.actions.ReadyToTest()])


class TestBareFlangeBringup(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('test_bare_flange_bringup_checker')

    def tearDown(self):
        self.node.destroy_node()

    def test_the_merged_joint_states_hold_the_arm_alone(self):
        messages = []
        self.node.create_subscription(JointState, '/merged_joint_states', messages.append, 10)
        deadline = time.time() + WAIT_S
        while time.time() < deadline and not messages:
            rclpy.spin_once(self.node, timeout_sec=0.2)
        self.assertTrue(messages, 'No message on /merged_joint_states')
        self.assertEqual(set(messages[-1].name), ARM_JOINTS)

    def test_no_node_of_the_gripper_is_started(self):
        deadline = time.time() + WAIT_S
        names = []
        while time.time() < deadline and 'controller_manager' not in [name for name, _ in names]:
            rclpy.spin_once(self.node, timeout_sec=0.2)
            names = self.node.get_node_names_and_namespaces()
        self.assertIn(('controller_manager', '/'), names)
        self.assertEqual([name for name, namespace in names if 'onrobot' in namespace], [])
