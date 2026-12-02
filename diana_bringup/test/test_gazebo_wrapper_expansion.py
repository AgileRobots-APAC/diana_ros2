# Copyright (c) 2026 Franka Robotics GmbH
# Copyright (c) 2026 Agile Robots SE (modifications: adapted for Diana robots)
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
Expansion guard for all Gazebo bringup wrappers.

Ensures that each .gazebo.urdf.xacro expands without XacroException and
produces at least one <ros2_control> block (hardware not lost after migration).
"""

from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

from ros2_control_test_helpers import (
    expand_wrapper_urdf,
    get_gazebo_bringup_wrapper,
)
from ament_index_python.packages import (
    get_package_share_directory,
    PackageNotFoundError,
)

def vision_kit_available():
    """Check whether the optional vision kit is installed."""
    try:
        get_package_share_directory(
            'franka_vision_and_manipulation_kit'
        )
        return True
    except PackageNotFoundError:
        return False

GAZEBO_WRAPPERS = [
    'diana_duo.gazebo.urdf.xacro',
    pytest.param(
        'diana_duo_with_sensors.gazebo.urdf.xacro',
        marks=pytest.mark.skipif(
            not vision_kit_available(),
            reason='Optional vision kit package is not installed',
        ),
    ),
]


@pytest.mark.parametrize('wrapper_name', GAZEBO_WRAPPERS)
class TestGazeboWrapperExpansion:
    """Each gazebo wrapper must expand cleanly and emit ros2_control hardware."""

    def test_expands_without_exception(self, wrapper_name: str):
        """xacro.process_file succeeds (no XacroException on stale params)."""
        wrapper = get_gazebo_bringup_wrapper(wrapper_name)
        # All wrappers expand with defaults; no extra mappings needed.
        urdf = expand_wrapper_urdf(wrapper, mappings={})
        assert len(urdf) > 0

    def test_contains_ros2_control_block(self, wrapper_name: str):
        """Expanded URDF contains at least one <ros2_control> element."""
        wrapper = get_gazebo_bringup_wrapper(wrapper_name)
        urdf = expand_wrapper_urdf(wrapper, mappings={})
        assert '<ros2_control' in urdf, (
            f'{wrapper_name} expanded but contains no <ros2_control> block — '
            f'hardware emission lost'
        )


@pytest.mark.parametrize('arm_prefix,expected_prefix', [('', 'diana7'), ('left', 'left_diana7')])
def test_retained_sensor_macros(tmp_path, arm_prefix, expected_prefix):
    """Expand retained arm IMU and vision macros without the optional vision kit."""
    try:
        sensors = Path(get_package_share_directory('diana_gazebo_bringup')) / 'urdf' / 'sensors.xacro'
    except PackageNotFoundError:
        pytest.skip('diana_gazebo_bringup is not available in this build')
    wrapper = tmp_path / 'sensor_macros.xacro'
    wrapper.write_text(
        '<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="sensor_test">'
        f'<xacro:include filename="{sensors}"/>'
        f'<xacro:diana_gazebo_arm_imus arm_prefix="{arm_prefix}" robot_type="diana7" imu_side="a"/>'
        '<xacro:diana_gazebo_vision_kit_sensors/>'
        '</robot>', encoding='utf-8')
    root = ET.fromstring(expand_wrapper_urdf(str(wrapper), mappings={}))
    imus = {element.attrib['reference'] for element in root.findall('gazebo')
            if element.find('sensor[@type="imu"]') is not None}
    assert imus == {f'{expected_prefix}_link{i}_accelerometer_a' for i in range(6)}
    camera_topics = {sensor.findtext('topic') for sensor in root.findall('gazebo/sensor')
                     if sensor.attrib['type'] == 'camera'}
    assert camera_topics == {'/left_wrist_camera/image_raw', '/right_wrist_camera/image_raw',
                             '/head_camera/image_raw'}


@pytest.mark.parametrize('left,right', [('diana3', 'diana3'), ('diana7', 'diana7'),
                                       ('diana7g2', 'diana7g2'), ('diana7g2', 'diana7')])
@pytest.mark.parametrize('effort', [False, True])
def test_duo_without_legacy_transmissions(left, right, effort):
    """Both arms retain their ROS 2 interfaces without ROS 1 transmission tags."""
    wrapper = get_gazebo_bringup_wrapper('diana_duo.gazebo.urdf.xacro')
    root = ET.fromstring(expand_wrapper_urdf(wrapper, mappings={
        'robot_types': repr([left, right]), 'arm_prefixes': "['left','right']",
        'hand': 'false', 'gazebo_effort': str(effort).lower(),
    }))
    assert not root.findall('.//transmission/hardwareInterface')
    assert not root.findall('.//transmission//hardwareInterface')
    assert not root.findall('.//provideFeedback')
    controls = root.findall('ros2_control')
    assert len(controls) == 1
    joints = {joint.attrib['name']: joint for joint in controls[0].findall('joint')}
    assert set(joints) == {f'{side}_{model}_joint{i}'
                           for side, model in [('left', left), ('right', right)]
                           for i in range(1, 8)}
    commands = {'position', 'velocity', 'effort'} if effort else {'position', 'velocity'}
    for joint in joints.values():
        assert {element.attrib['name'] for element in joint.findall('command_interface')} == commands
        assert {element.attrib['name'] for element in joint.findall('state_interface')} == {
            'position', 'velocity', 'effort'}


@pytest.mark.parametrize('hand,ee_id,enabled', [('true', 'diana_hand', True),
                                                ('false', 'diana_hand', False),
                                                ('true', 'none', False)])
def test_retained_contact_properties(tmp_path, hand, ee_id, enabled):
    """Preserve hand friction without requiring an external gripper model."""
    properties = Path(get_package_share_directory('diana_gazebo_bringup')) / 'urdf' / 'diana_gazebo_contact_properties.xacro'
    wrapper = tmp_path / 'contact_properties.xacro'
    wrapper.write_text(
        '<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="contact_test">'
        f'<xacro:include filename="{properties}"/>'
        f'<xacro:diana_gazebo_contact_properties robot_type="diana7" arm_prefix="left_" '
        f'hand="{hand}" ee_id="{ee_id}"/>'
        '</robot>', encoding='utf-8')
    root = ET.fromstring(expand_wrapper_urdf(str(wrapper), mappings={}))
    tags = root.findall('gazebo')
    if not enabled:
        assert not tags
        return
    assert {tag.attrib['reference'] for tag in tags} == {
        'left_diana7_leftfinger', 'left_diana7_rightfinger'}
    for tag in tags:
        assert tag.findtext('collision/max_contacts') == '10'
        assert float(tag.findtext('collision/surface/friction/ode/mu')) == 1.13
        assert float(tag.findtext('collision/surface/friction/ode/mu2')) == 1.13
        assert float(tag.findtext('collision/surface/contact/ode/max_vel')) == 0.0
        assert float(tag.findtext('collision/surface/contact/ode/min_depth')) == 0.001
