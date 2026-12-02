#  Copyright (c) 2026 diana Robotics GmbH
#
#  Licensed under the Apache License, Version 2.0 (the "License");
#  you may not use this file except in compliance with the License.
#  You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
#  Unless required by applicable law or agreed to in writing, software
#  distributed under the License is distributed on an "AS IS" BASIS,
#  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#  See the License for the specific language governing permissions and
#  limitations under the License.

"""Validate all first-party launch files parse without errors."""

import importlib.util
import os
from types import SimpleNamespace

from ament_index_python.packages import (
    get_package_share_directory,
    PackageNotFoundError,
)

from launch import LaunchContext, LaunchDescription

import pytest


LAUNCH_FILES = [
    ('diana_bringup', 'diana.launch.py'),
    ('diana_bringup', 'diana_duo.launch.py'),
    ('diana_bringup', 'diana.example_controllers.launch.py'),
    ('diana_bringup', 'diana.joint_impedance_with_ik_example_controller.launch.py'),
    ('diana_moveit_config', 'moveit.launch.py'),
    ('diana_moveit_config', 'move_group.launch.py'),
    ('diana_moveit_config', 'moveit_duo.launch.py'),
    ('diana_moveit_config', 'move_group_duo.launch.py'),
    ('diana_moveit_config', 'moveit_gazebo.launch.py'),
    ('diana_moveit_config', 'moveit_duo_gazebo.launch.py'),
    ('diana_gazebo_bringup', 'visualize_diana_robot.launch.py'),
    ('diana_gazebo_bringup', 'gazebo_diana_arm_example_controller.launch.py'),
    ('diana_gazebo_bringup', 'gazebo_diana_duo_example_controller.launch.py'),
]


def load_launch_module(package_name: str, launch_file_name: str):
    """Load a launch file as a Python module."""
    # This test intentionally spans launch files owned by other packages (e.g.
    # the MoveIt configs). Those cannot be declared as diana_bringup test
    # dependencies without a circular dependency, so in isolated
    # (--packages-up-to) builds they may be absent. Skip rather than fail there;
    # full-workspace CI still exercises every launch file.
    try:
        package_directory = get_package_share_directory(package_name)
    except PackageNotFoundError:
        pytest.skip(f'Package {package_name} not available in this build')
    launch_file = os.path.join(package_directory, 'launch', launch_file_name)

    assert os.path.exists(launch_file), f'Launch file not found: {launch_file}'

    module_name = (
        f'launch_test_{package_name}_{launch_file_name.removesuffix(".py").replace(".", "_")}'
    )
    spec = importlib.util.spec_from_file_location(module_name, launch_file)
    assert spec is not None and spec.loader is not None, (
        f'Unable to create an import spec for {launch_file}'
    )

    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    assert hasattr(module, 'generate_launch_description'), (
        f'{launch_file} has no generate_launch_description()'
    )

    return launch_file, module


def load_launch_description(
    package_name: str, launch_file_name: str
) -> tuple[str, LaunchDescription]:
    """Load a launch file and return its LaunchDescription."""
    launch_file, module = load_launch_module(package_name, launch_file_name)
    return launch_file, module.generate_launch_description()


@pytest.mark.parametrize(
    'package_name,launch_file_name',
    LAUNCH_FILES,
    ids=[f'{package_name}/{launch_file_name}' for package_name, launch_file_name in LAUNCH_FILES],
)
def test_launch_file_parses(package_name: str, launch_file_name: str) -> None:
    """Verify launch file loads and generates a valid LaunchDescription."""
    launch_file, launch_description = load_launch_description(package_name, launch_file_name)

    assert launch_description is not None
    assert launch_description.entities, (
        f'{package_name}/{launch_file_name} generated an empty LaunchDescription'
    )

    declared_arguments = launch_description.get_launch_arguments(conditional_inclusion=True)
    assert all(argument.name for argument in declared_arguments), (
        f'{launch_file} contains an invalid launch argument declaration'
    )


@pytest.fixture
def duo_gazebo_launch_module():
    """Load the Duo Gazebo launch without starting any processes."""
    _, module = load_launch_module(
        'diana_gazebo_bringup', 'gazebo_diana_duo_example_controller.launch.py')
    return module


@pytest.mark.parametrize('namespace,inherited,valid', [
    ('', '', True),
    ('/', '', True),
    ('', '/', True),
    ('robot', '', False),
    ('/robot', '', False),
    ('', '/robot', False),
])
def test_duo_gazebo_root_namespace(duo_gazebo_launch_module, namespace, inherited, valid):
    """Only root namespace is supported, including inherited launch namespaces."""
    context = LaunchContext()
    context.launch_configurations['namespace'] = namespace
    context.launch_configurations['ros_namespace'] = inherited
    if valid:
        assert duo_gazebo_launch_module.validate_root_namespace(context) == []
    else:
        with pytest.raises(ValueError, match='requires the root ROS namespace'):
            duo_gazebo_launch_module.validate_root_namespace(context)


@pytest.mark.parametrize('returncode,is_shutdown', [(0, False), (1, False), (0, True), (1, True)])
def test_duo_gazebo_spawn_exit(duo_gazebo_launch_module, returncode, is_shutdown):
    """Only start the broadcaster after successful robot creation."""
    event = SimpleNamespace(returncode=returncode)
    context = SimpleNamespace(is_shutdown=is_shutdown)
    broadcaster = object()
    callback = duo_gazebo_launch_module.spawn_broadcaster_after_robot
    if is_shutdown:
        assert callback(event, context, broadcaster) == []
    elif returncode:
        with pytest.raises(RuntimeError, match='Failed to spawn the Diana Duo'):
            callback(event, context, broadcaster)
    else:
        assert callback(event, context, broadcaster) == [broadcaster]


### Temporarily require identical arm types for Diana Duo. ###
# @pytest.mark.parametrize('controller_name', ['', '   ', 'duo_motion'])
# def test_duo_bringup_controller_override(monkeypatch, controller_name):
@pytest.mark.parametrize('controller_name', ['', '   ', 'duo_motion'])
@pytest.mark.parametrize('robot_type', ['diana3', 'diana7', 'diana7g2'])
def test_duo_bringup_controller_override(monkeypatch, controller_name, robot_type):
###############################################################
    """Use a single controller configuration and keep motion opt-in."""
    _, module = load_launch_module('diana_bringup', 'diana_duo.launch.py')
    monkeypatch.setattr(module, 'Node', lambda **kwargs: kwargs)
    monkeypatch.setattr(module, 'load_yaml', lambda _: {'DIANA_DUO': {
        ### Temporarily require identical arm types for Diana Duo. ###
        # 'robot_types': ['diana3', 'diana7'],
        'robot_types': [robot_type, robot_type],
        ###############################################################
        'robot_ips': ['unused', 'unused'],
        'arm_prefixes': ['left', 'right'],
        'use_fake_hardware': 'true',
        'load_gripper': 'false',
    }})
    monkeypatch.setattr(module.xacro, 'process_file', lambda *args, **kwargs:
                        SimpleNamespace(toprettyxml=lambda **kw: '<robot/>'))
    context = LaunchContext()
    override = '/tmp/custom_duo_controllers.yaml'
    context.launch_configurations.update({
        'robot_config_file': 'unused.yaml',
        'controllers_yaml': override,
        'controller_name': controller_name,
        'use_rviz': 'true',
    })
    nodes = module.generate_robot_nodes(context)
    manager = next(n for n in nodes if n['executable'] == 'ros2_control_node')
    assert manager['parameters'][0] == override
    spawners = [n for n in nodes if n['executable'] == 'spawner']
    assert [n['arguments'][0] for n in spawners] == (
        ['joint_state_broadcaster', 'duo_motion'] if controller_name.strip()
        else ['joint_state_broadcaster'])
    for spawner in spawners:
        assert spawner['package'] == 'controller_manager'
        args = spawner['arguments']
        assert args[args.index('--param-file') + 1] == override
    publisher = next(n for n in nodes if n['executable'] == 'joint_state_publisher')
    assert publisher['parameters'][0]['source_list'] == ['diana/joint_states']
    rviz = next(n for n in nodes if n['executable'] == 'rviz2')
    assert rviz['arguments'][1].perform(context).endswith('/diana_duo.visualize.rviz')


def test_single_example_controller_override(monkeypatch):
    """Spawn an arbitrary controller instance and forward its YAML to bringup."""
    _, module = load_launch_module('diana_bringup', 'diana.example_controllers.launch.py')
    monkeypatch.setattr(module, 'Node', lambda **kwargs: kwargs)
    monkeypatch.setattr(module, 'IncludeLaunchDescription', lambda source, **kwargs: {
        'included': dict(kwargs['launch_arguments'])})
    monkeypatch.setattr(module, 'load_yaml', lambda _: {'ROBOT1': {
        'robot_type': 'diana3', 'robot_ip': 'unused', 'arm_prefix': '',
        'namespace': 'test_robot', 'load_gripper': 'false',
        'use_fake_hardware': 'true', 'fake_sensor_commands': 'false',
        'joint_state_rate': 30, 'use_rviz': 'false',
    }})
    context = LaunchContext()
    override = '/tmp/custom_single_controllers.yaml'
    context.launch_configurations.update({
        'robot_config_file': 'unused.yaml', 'controller_names': 'my_motion',
        'controllers_yaml': override, 'robot_ips': '',
    })
    included, spawner = module.generate_robot_nodes(context)
    assert included['included']['controllers_yaml'] == override
    assert included['included']['namespace'] == 'test_robot'
    assert spawner['package'] == 'controller_manager'
    assert spawner['executable'] == 'spawner'
    assert spawner['namespace'] == 'test_robot'
    assert spawner['arguments'][0] == 'my_motion'
    args = spawner['arguments']
    assert args[args.index('--param-file') + 1] == override


def test_bringup_controller_yaml_complete():
    """Ensure a standard YAML parser sees every controller parameter section."""
    import yaml

    path = os.path.join(get_package_share_directory('diana_bringup'),
                        'config', 'controllers.yaml')
    with open(path, encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    wildcard = config['/**']
    manager = wildcard['controller_manager']['ros__parameters']
    for name in ('joint_state_broadcaster', 'joint_impedance_example_controller',
                 'joint_impedance_with_ik_example_controller',
                 'move_to_start_example_controller',
                 'diana_duo_joint_impedance_example_controller',
                 'diana_robot_state_broadcaster'):
        assert 'type' in manager[name]
        if name != 'joint_state_broadcaster':
            assert 'ros__parameters' in wildcard[name]


### Temporarily require identical arm types for Diana Duo. ###
DUO_TEST_MODELS = ('diana3', 'diana7', 'diana7g2')
DUO_TEST_MIXED_PAIRS = [
    (left, right) for left in DUO_TEST_MODELS for right in DUO_TEST_MODELS
    if left != right
]
DUO_SAME_TYPE_ERROR = 'Diana Duo currently requires two arms of the same robot type'


@pytest.mark.parametrize('left,right', DUO_TEST_MIXED_PAIRS)
@pytest.mark.parametrize('use_fake_hardware', ['true', 'false'])
def test_duo_bringup_rejects_mixed_types(monkeypatch, left, right, use_fake_hardware):
    """Reject mixed arms before creating nodes or processing the robot description."""
    _, module = load_launch_module('diana_bringup', 'diana_duo.launch.py')
    monkeypatch.setattr(module, 'load_yaml', lambda _: {'DIANA_DUO': {
        'robot_types': [left, right],
        'robot_ips': ['unused', 'unused'],
        'arm_prefixes': ['left', 'right'],
        'use_fake_hardware': use_fake_hardware,
        'load_gripper': 'false',
    }})

    def unexpected_setup(*args, **kwargs):
        pytest.fail('Mixed-model Duo must be rejected before node or URDF setup')

    monkeypatch.setattr(module, 'Node', unexpected_setup)
    monkeypatch.setattr(module.xacro, 'process_file', unexpected_setup)
    context = LaunchContext()
    context.launch_configurations.update({
        'robot_config_file': 'unused.yaml',
        'controllers_yaml': '/tmp/unused_controllers.yaml',
        'controller_name': '',
        'use_rviz': 'false',
    })
    with pytest.raises(RuntimeError, match=DUO_SAME_TYPE_ERROR):
        module.generate_robot_nodes(context)


@pytest.mark.parametrize('left', DUO_TEST_MODELS)
@pytest.mark.parametrize('right', DUO_TEST_MODELS)
def test_duo_gazebo_model_pairs(duo_gazebo_launch_module, left, right):
    """Check the early Gazebo validation for all ordered model pairs."""
    context = LaunchContext()
    context.launch_configurations.update({
        'robot_type': 'diana3',
        'left_robot_type': left,
        'right_robot_type': right,
    })
    if left == right:
        assert duo_gazebo_launch_module.validate_duo_robot_types(context) == []
        assert duo_gazebo_launch_module.get_robot_types(context) == [left, right]
    else:
        with pytest.raises(RuntimeError, match=DUO_SAME_TYPE_ERROR):
            duo_gazebo_launch_module.validate_duo_robot_types(context)


@pytest.mark.parametrize('model', DUO_TEST_MODELS)
@pytest.mark.parametrize('left_override,right_override', [('', ''), ('', 'same'), ('same', '')])
def test_duo_gazebo_default_model(duo_gazebo_launch_module, model,
                                  left_override, right_override):
    """Retain the default robot_type and optional per-arm overrides."""
    context = LaunchContext()
    context.launch_configurations.update({
        'robot_type': model,
        'left_robot_type': model if left_override else '',
        'right_robot_type': model if right_override else '',
    })
    assert duo_gazebo_launch_module.validate_duo_robot_types(context) == []
    assert duo_gazebo_launch_module.get_robot_types(context) == [model, model]


@pytest.mark.parametrize('left,right', [('diana3', ''), ('', 'diana7g2')])
def test_duo_gazebo_rejects_partial_mixed_override(duo_gazebo_launch_module, left, right):
    """Reject mixed models when only one arm overrides the default robot_type."""
    context = LaunchContext()
    context.launch_configurations.update({
        'robot_type': 'diana7',
        'left_robot_type': left,
        'right_robot_type': right,
    })
    with pytest.raises(RuntimeError, match=DUO_SAME_TYPE_ERROR):
        duo_gazebo_launch_module.validate_duo_robot_types(context)
###############################################################
