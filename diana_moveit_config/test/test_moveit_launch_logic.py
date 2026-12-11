# Copyright (c) 2026 Agile Robots SE
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Launch-logic tests for the diana_moveit_config launch files.

Call each launch file's OpaqueFunction with a prepared LaunchContext.
Replace Node and ExecuteProcess with recorders so no process is started.
Inspect the selected configs, controllers and parameters for each arm type.
"""

import importlib.util
import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.substitutions import TextSubstitution
import pytest
import xacro
import yaml


ARM_ROBOT_TYPES = ['diana3', 'diana7', 'diana7g2']
UNSUPPORTED_ROBOT_TYPES = [
    '',
    'fr3',
    'diana',
    'Diana3',
    'diana7g',
    ' diana3',
]


class RecordedAction:
    """Record a launch action's constructor arguments."""

    def __init__(self, *args, **kwargs):
        self.args = args
        self.kwargs = kwargs


def load_launch_module(launch_file_name):
    """Import an installed launch file and replace process actions."""
    launch_path = os.path.join(
        get_package_share_directory('diana_moveit_config'),
        'launch',
        launch_file_name,
    )
    module_name = 'diana_moveit_' + launch_file_name.replace('.', '_')
    spec = importlib.util.spec_from_file_location(module_name, launch_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    module.Node = RecordedAction
    if hasattr(module, 'ExecuteProcess'):
        module.ExecuteProcess = RecordedAction

    return module


def make_context(**launch_configurations):
    """Create a LaunchContext with explicit configurations."""
    context = LaunchContext()
    context.launch_configurations.update(launch_configurations)
    return context


def moveit_context(robot_type, use_fake_hardware):
    """Prepare configurations for moveit.launch.py."""
    return make_context(
        robot_ip='',
        use_fake_hardware=use_fake_hardware,
        fake_sensor_commands='false',
        namespace='',
        load_gripper='false',
        ee_id='none',
        robot_type=robot_type,
        use_rviz='false',
        db='False',
    )


def move_group_context(robot_type, arm_prefix):
    """Prepare configurations for move_group.launch.py."""
    return make_context(
        robot_ip='',
        load_gripper='false',
        use_fake_hardware='true',
        fake_sensor_commands='false',
        namespace='',
        arm_prefix=arm_prefix,
        ee_id='none',
        use_rviz='false',
        use_sim_time='false',
        robot_description_file='',
        robot_type=robot_type,
        db='False',
    )


def nodes_by_executable(actions):
    """Index recorded nodes, identifying spawners by controller name."""
    nodes = {}
    for action in actions:
        executable = action.kwargs.get('executable')
        if executable is None:
            continue

        if executable == 'spawner':
            executable = 'spawner:' + action.kwargs['arguments'][0]

        assert executable not in nodes, f'Duplicate node {executable}'
        nodes[executable] = action

    return nodes


def spawned_controllers(actions, context):
    """Return controllers whose Jazzy Node spawners are enabled."""
    controllers = []
    for action in actions:
        if action.kwargs.get('executable') != 'spawner':
            continue

        condition = action.kwargs.get('condition')
        if condition is None or condition.evaluate(context):
            controllers.append(action.kwargs['arguments'][0])

    return controllers


def merged_parameters(node):
    """Merge dictionary parameters supplied to a recorded node."""
    merged = {}
    for parameter in node.kwargs['parameters']:
        if isinstance(parameter, dict):
            merged.update(parameter)
    return merged


def xacro_file_of(parameter_value):
    """Find the xacro file referenced by a ParameterValue Command."""
    commands = parameter_value.value
    if not isinstance(commands, list):
        commands = [commands]

    texts = [
        substitution.text.strip()
        for command in commands
        for substitution in command.command
        if isinstance(substitution, TextSubstitution)
    ]
    xacro_files = [text for text in texts if text.endswith('.xacro')]

    assert len(xacro_files) == 1, (
        f'Expected exactly one .xacro file, got {xacro_files}'
    )
    return xacro_files[0]


def srdf_group_names(srdf_xacro_file, mappings):
    """Expand an SRDF xacro and return its planning group names."""
    srdf = xacro.process_file(srdf_xacro_file, mappings=mappings).toxml()
    return {
        group.get('name')
        for group in ET.fromstring(srdf).findall('group')
    }


def deep_merge(target, source):
    """Recursively merge a source mapping into the target."""
    for key, value in source.items():
        if isinstance(value, dict) and isinstance(target.get(key), dict):
            deep_merge(target[key], value)
        else:
            target[key] = value
    return target


def load_ros_parameter_file(path):
    """Load ROS parameters, merging repeated top-level mapping keys."""
    with open(path, encoding='utf-8') as config_file:
        root = yaml.compose(config_file)

    merged = {}
    for key_node, value_node in root.value:
        value = yaml.safe_load(yaml.serialize(value_node))
        deep_merge(merged.setdefault(key_node.value, {}), value)

    return merged


def load_controller_manager_config(path):
    """Read controller manager declarations and controller parameters."""
    wildcard = load_ros_parameter_file(path)['/**']
    manager = wildcard['controller_manager']['ros__parameters']
    controllers = {
        name: section['ros__parameters']
        for name, section in wildcard.items()
        if name != 'controller_manager'
    }
    return manager, controllers


@pytest.mark.parametrize('use_fake_hardware', ['true', 'false'])
@pytest.mark.parametrize('robot_type', ARM_ROBOT_TYPES)
class TestMoveitLaunch:
    """Check each arm's configuration in moveit.launch.py."""

    def generate(self, robot_type, use_fake_hardware):
        module = load_launch_module('moveit.launch.py')
        context = moveit_context(robot_type, use_fake_hardware)
        return module.generate_robot_nodes(context), context

    def test_ros2_control_config_matches_hardware_mode(
        self, robot_type, use_fake_hardware
    ):
        """Use position controllers for fake hardware and effort for real."""
        actions, _ = self.generate(robot_type, use_fake_hardware)
        control_node = nodes_by_executable(actions)['ros2_control_node']
        config_paths = [
            parameter
            for parameter in control_node.kwargs['parameters']
            if isinstance(parameter, str)
        ]
        assert len(config_paths) == 1, config_paths

        expected_name = (
            'ros_controllers_fake.yaml'
            if use_fake_hardware == 'true'
            else 'ros_controllers.yaml'
        )
        config_path = config_paths[0]
        assert config_path.endswith(
            os.path.join('config', robot_type, expected_name)
        )
        assert os.path.isfile(config_path), config_path

        _, controllers = load_controller_manager_config(config_path)
        expected_interface = (
            'position' if use_fake_hardware == 'true' else 'effort'
        )
        arm_controller = controllers[f'{robot_type}_arm_controller']
        assert arm_controller['command_interfaces'] == [expected_interface]

    def test_spawned_controllers_are_declared(
        self, robot_type, use_fake_hardware
    ):
        """Check enabled spawners against controller manager declarations."""
        actions, context = self.generate(robot_type, use_fake_hardware)
        spawned = spawned_controllers(actions, context)

        expected = [
            f'{robot_type}_arm_controller',
            'joint_state_broadcaster',
        ]
        if use_fake_hardware == 'false':
            expected.append('diana_robot_state_broadcaster')

        assert sorted(spawned) == sorted(expected)

        control_node = nodes_by_executable(actions)['ros2_control_node']
        config_path = next(
            parameter
            for parameter in control_node.kwargs['parameters']
            if isinstance(parameter, str)
        )
        manager, _ = load_controller_manager_config(config_path)
        for controller in spawned:
            assert controller in manager, (
                f'{controller} is not declared in {config_path}'
            )

    def test_robot_state_broadcaster_only_on_real_hardware(
        self, robot_type, use_fake_hardware
    ):
        """Skip the libdiana state broadcaster in fake mode."""
        actions, context = self.generate(robot_type, use_fake_hardware)
        spawner = nodes_by_executable(actions)[
            'spawner:diana_robot_state_broadcaster'
        ]
        assert spawner.kwargs['condition'].evaluate(context) == (
            use_fake_hardware == 'false'
        )

    def test_move_group_uses_arm_configs(
        self, robot_type, use_fake_hardware
    ):
        """Check kinematics, OMPL group and trajectory controller joints."""
        actions, _ = self.generate(robot_type, use_fake_hardware)
        parameters = merged_parameters(
            nodes_by_executable(actions)['move_group']
        )
        group = f'{robot_type}_arm'

        assert list(parameters['robot_description_kinematics'][group]) == [
            'kinematics_solver',
            'kinematics_solver_search_resolution',
            'kinematics_solver_timeout',
        ]
        assert group in parameters['move_group']

        simple_manager = parameters['moveit_simple_controller_manager']
        assert simple_manager['controller_names'] == [
            f'{robot_type}_arm_controller'
        ]
        assert simple_manager[f'{robot_type}_arm_controller']['joints'] == [
            f'{robot_type}_joint{index}' for index in range(1, 8)
        ]

    def test_rviz_uses_arm_config(
        self, robot_type, use_fake_hardware
    ):
        """Check the generated RViz configuration against its arm source."""
        actions, context = self.generate(robot_type, use_fake_hardware)
        rviz = nodes_by_executable(actions)['rviz2']

        flag, rviz_config = rviz.kwargs['arguments']
        assert flag == '-d'
        assert os.path.isfile(rviz_config), rviz_config

        source = os.path.join(
            get_package_share_directory('diana_moveit_config'),
            'rviz',
            f'moveit_{robot_type}.rviz',
        )
        with open(source, encoding='utf-8') as stream:
            expected = yaml.safe_load(stream)
        with open(rviz_config, encoding='utf-8') as stream:
            actual = yaml.safe_load(stream)

        # An empty namespace preserves the original RViz configuration.
        assert actual == expected
        assert not rviz.kwargs['condition'].evaluate(context)

    def test_description_xacros_exist_and_define_arm_group(
        self, robot_type, use_fake_hardware
    ):
        """Check description paths and the SRDF planning group."""
        actions, _ = self.generate(robot_type, use_fake_hardware)
        parameters = merged_parameters(
            nodes_by_executable(actions)['move_group']
        )

        urdf_xacro = xacro_file_of(parameters['robot_description'])
        srdf_xacro = xacro_file_of(
            parameters['robot_description_semantic']
        )
        assert os.path.isfile(urdf_xacro), urdf_xacro
        assert os.path.isfile(srdf_xacro), srdf_xacro
        assert srdf_xacro.endswith(
            os.path.join(robot_type, f'{robot_type}.srdf.xacro')
        )

        groups = srdf_group_names(
            srdf_xacro, {'hand': 'false', 'ee_id': 'none'}
        )
        assert f'{robot_type}_arm' in groups, groups


@pytest.mark.parametrize('arm_prefix', ['', 'left'])
@pytest.mark.parametrize('robot_type', ARM_ROBOT_TYPES)
class TestMoveGroupLaunch:
    """Check move_group.launch.py and prefixed planning groups."""

    def generate(self, robot_type, arm_prefix):
        module = load_launch_module('move_group.launch.py')
        context = move_group_context(robot_type, arm_prefix)
        return module.generate_robot_nodes(context)

    def test_move_group_without_ros2_control(
        self, robot_type, arm_prefix
    ):
        """Declare move_group and optional RViz without ros2_control."""
        actions = self.generate(robot_type, arm_prefix)
        nodes = nodes_by_executable(actions)

        assert set(nodes) == {'move_group', 'rviz2'}
        context = move_group_context(robot_type, arm_prefix)
        assert not nodes['rviz2'].kwargs['condition'].evaluate(context)

    def test_kinematics_group_matches_srdf_group(
        self, robot_type, arm_prefix
    ):
        """Match the prefixed kinematics group to the expanded SRDF."""
        actions = self.generate(robot_type, arm_prefix)
        parameters = merged_parameters(
            nodes_by_executable(actions)['move_group']
        )
        expected_group = (
            f'{arm_prefix}_{robot_type}_arm'
            if arm_prefix
            else f'{robot_type}_arm'
        )

        kinematics_groups = list(
            parameters['robot_description_kinematics']
        )
        assert kinematics_groups == [expected_group]

        srdf_xacro = xacro_file_of(
            parameters['robot_description_semantic']
        )
        groups = srdf_group_names(
            srdf_xacro,
            {'hand': 'false', 'arm_prefix': arm_prefix},
        )
        assert expected_group in groups, groups

    def test_urdf_xacro_exists(self, robot_type, arm_prefix):
        """Check the installed bringup URDF wrapper used by Jazzy."""
        actions = self.generate(robot_type, arm_prefix)
        parameters = merged_parameters(
            nodes_by_executable(actions)['move_group']
        )
        urdf_xacro = xacro_file_of(parameters['robot_description'])

        assert urdf_xacro == os.path.join(
            get_package_share_directory('diana_bringup'),
            'urdf',
            'diana.urdf.xacro',
        )
        assert os.path.isfile(urdf_xacro), urdf_xacro


@pytest.mark.parametrize(
    'launch_file',
    ['moveit.launch.py', 'move_group.launch.py'],
)
@pytest.mark.parametrize('robot_type', UNSUPPORTED_ROBOT_TYPES)
def test_launch_rejects_unsupported_robot_type(launch_file, robot_type):
    """Reject unsupported models at Jazzy's argument declaration."""
    module = load_launch_module(launch_file)
    declarations = [
        action
        for action in module.generate_launch_description().entities
        if isinstance(action, DeclareLaunchArgument)
        and action.name == 'robot_type'
    ]
    assert len(declarations) == 1

    declaration = declarations[0]
    assert list(declaration.choices) == ARM_ROBOT_TYPES

    context = make_context(robot_type=robot_type)
    with pytest.raises(RuntimeError):
        declaration.execute(context)


@pytest.mark.parametrize('left_model', ARM_ROBOT_TYPES)
@pytest.mark.parametrize('right_model', ARM_ROBOT_TYPES)
def test_duo_planning_configs_match_each_arm(
    tmp_path, left_model, right_model
):
    """Match each arm's planning parameters to its own model."""
    config_file = tmp_path / 'duo.yaml'
    config_file.write_text(
        yaml.safe_dump({
            'DIANA_DUO': {
                'robot_types': repr([left_model, right_model]),
                'arm_prefixes': repr(['left', 'right']),
                'namespace': '',
            }
        }),
        encoding='utf-8',
    )

    module = load_launch_module('move_group_duo.launch.py')
    context = make_context(
        robot_config_file=str(config_file),
        use_rviz='false',
        use_sim_time='false',
        rviz_config_file='moveit_diana_duo.rviz',
        robot_description_file='',
        diana_duo_robot_description_xml='',
        diana_gazebo_description_xml='',
    )
    actions = module.generate_robot_nodes(context)
    parameters = merged_parameters(
        nodes_by_executable(actions)['move_group']
    )

    share = get_package_share_directory('diana_moveit_config')

    def source_yaml(model, filename):
        path = os.path.join(share, 'config', model, filename)
        with open(path, encoding='utf-8') as stream:
            return yaml.safe_load(stream)

    expected_groups = set()
    expected_joints = set()
    expected_planners = {}
    expected_controllers = []

    manager = parameters['moveit_simple_controller_manager']
    planning = parameters['robot_description_planning']
    ompl = parameters['ompl']

    for prefix, model in (
        ('left', left_model),
        ('right', right_model),
    ):
        source_group = f'{model}_arm'
        group = f'{prefix}_{source_group}'
        joints = [
            f'{prefix}_{model}_joint{i}' for i in range(1, 8)
        ]
        controller = f'{group}_controller'

        expected_groups.add(group)
        expected_joints.update(joints)
        expected_controllers.append(controller)

        kinematics = source_yaml(model, 'kinematics.yaml')
        assert (
            parameters['robot_description_kinematics'][group]
            == kinematics[source_group]
        )

        limits = source_yaml(model, 'joint_limits.yaml')
        for joint, settings in limits['joint_limits'].items():
            assert (
                planning['joint_limits'][f'{prefix}_{joint}']
                == settings
            )

        source_ompl = source_yaml(model, 'ompl_planning.yaml')
        planner_ids = {
            name: f'{prefix}_{name}'
            for name in source_ompl['planner_configs']
        }
        expected_planners.update({
            planner_ids[name]: settings
            for name, settings
            in source_ompl['planner_configs'].items()
        })

        expected_group = dict(source_ompl[source_group])
        expected_group['planner_configs'] = [
            planner_ids[name]
            for name in expected_group['planner_configs']
        ]
        if 'default_planner_config' in expected_group:
            expected_group['default_planner_config'] = planner_ids[
                expected_group['default_planner_config']
            ]

        assert ompl[group] == expected_group
        assert manager[controller]['joints'] == joints
        assert manager[controller]['type'] == 'FollowJointTrajectory'
        assert (
            manager[controller]['action_ns']
            == 'follow_joint_trajectory'
        )

    assert (
        set(parameters['robot_description_kinematics'])
        == expected_groups
    )
    assert set(planning['joint_limits']) == expected_joints
    assert ompl['planner_configs'] == expected_planners
    assert manager['controller_names'] == expected_controllers