# Copyright 2026 Tony Le, Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Check that the semantic description is generated for every cell and gripper."""

import xml.etree.ElementTree as ET

from launch import LaunchContext
from onrobot_description.config_loader import require
from onrobot_description.grippers import gripper_names
import pytest
from ur_onrobot_description.description_command import description_name, no_gripper
from ur_onrobot_moveit_config.parameters import load_file, moveit_config, moveit_controllers
from ur_onrobot_moveit_config.parameters import semantic_description
from ur_workspace_description.cells import cell_names, load_cell


def generate(cell, gripper, tf_prefix=''):
    values = {'cell': cell, 'onrobot_type': gripper, 'tf_prefix': tf_prefix}
    parameter = semantic_description(moveit_config(), values)['robot_description_semantic']
    return ET.fromstring(parameter.value[0].perform(LaunchContext()))


@pytest.mark.parametrize('cell', cell_names())
@pytest.mark.parametrize('gripper', gripper_names())
def test_every_cell_and_gripper_gives_a_semantic_description(cell, gripper):
    root = generate(cell, gripper)
    assert root.attrib['name'] == description_name(cell)
    groups = {group.attrib['name'] for group in root.findall('group')}
    assert groups >= {'ur_manipulator', 'gripper'}
    states = {state.attrib['name']: state for state in root.findall('group_state')}
    pan = float(states['home'].find('joint').attrib['value'])
    assert pan == pytest.approx(require(load_cell(cell), 'moveit', 'home_shoulder_pan'))
    pairs = root.findall('disable_collisions')
    furniture = any(pair.attrib['link2'] == 'table_top' for pair in pairs)
    assert furniture == (require(load_cell(cell), 'environment') is not None)


def test_the_prefix_reaches_the_planning_group():
    root = generate('basic', '2fg7', tf_prefix='cell_')
    chain = root.find('group').find('chain')
    assert chain.attrib == {'base_link': 'cell_base_link', 'tip_link': 'cell_gripper_tcp'}


@pytest.mark.parametrize('cell', cell_names())
def test_a_bare_flange_ends_the_arm_at_tool0_and_names_no_gripper_link(cell):
    root = generate(cell, no_gripper())
    assert [group.attrib['name'] for group in root.findall('group')] == ['ur_manipulator']
    assert root.find('group').find('chain').attrib['tip_link'] == 'tool0'
    assert root.findall('end_effector') == []
    named = {pair.attrib[key] for pair in root.findall('disable_collisions')
             for key in ('link1', 'link2')}
    assert not {name for name in named if 'onrobot' in name or 'finger' in name
                or name.startswith('cable_connector')}
    assert {'wrist_3_link', 'tool0'} <= named
    assert ('table_top' in named) == (require(load_cell(cell), 'environment') is not None)


def test_the_controllers_of_the_gripper_are_left_out_with_a_bare_flange():
    config = moveit_config()
    arm = list(require(config, 'arm_controllers'))
    name = require(config, 'controller_manager_section')
    values = {'onrobot_type': no_gripper(), 'trajectory_controller': arm[-1]}
    bare = moveit_controllers(config, values)[name]
    assert bare['controller_names'] == arm and set(bare) == set(arm) | {'controller_names'}
    assert [bare[controller]['default'] for controller in arm] == [False, True]
    held = moveit_controllers(config, dict(values, onrobot_type='2fg7'))[name]
    assert set(held['controller_names']) > set(arm)
    assert all(controller in held for controller in held['controller_names'])


def test_the_files_named_in_the_configuration_exist():
    config = moveit_config()
    for key in ('kinematics', 'joint_limits', 'ompl', 'pilz', 'moveit_controllers', 'servo'):
        assert load_file(config, key)
    controllers = load_file(config, 'moveit_controllers')
    section = controllers[require(config, 'controller_manager_section')]
    assert set(require(config, 'arm_controllers')) <= set(section)
