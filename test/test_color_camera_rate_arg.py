"""Tests for the `color_camera_rate` xacro argument of pilsbot.urdf.xacro.

It sets the update rate of the two colour sensors (oak_rgb, front_camera):
30, the robot's, by default, or 15 to render them on the mono and depth
cameras' ticks, which makes the sim faster. Nothing else changes, and the
real robot's URDF does not depend on it.
"""

import xml.etree.ElementTree as ET

import pytest

from test_cameras_arg import GAZEBO, run_xacro, urdf_of

COLOR = {'oak_rgb', 'front_camera'}


def rates(text, types=None):
    return {s.get('name'): float(s.findtext('update_rate'))
            for g in ET.fromstring(text).findall('gazebo') for s in g.findall('sensor')
            if types is None or s.get('type') in types}


# The image sensors; the GNSS (1 Hz) and IMU (100 Hz) have their own rates.
CAMERA_TYPES = {'camera', 'depth_camera'}


def test_default_is_the_robots_30():
    assert urdf_of(*GAZEBO) == urdf_of(*GAZEBO, 'color_camera_rate:=30')
    assert {name: rate for name, rate in rates(urdf_of(*GAZEBO)).items() if name in COLOR} == \
        {'oak_rgb': 30.0, 'front_camera': 30.0}


def test_15_sets_only_the_colour_sensors():
    at_30 = rates(urdf_of(*GAZEBO, 'color_camera_rate:=30'))
    at_15 = rates(urdf_of(*GAZEBO, 'color_camera_rate:=15'))
    assert at_15 == {name: 15.0 if name in COLOR else rate for name, rate in at_30.items()}
    # The mono and depth cameras stay at 15: all cameras then share ticks.
    assert set(rates(urdf_of(*GAZEBO, 'color_camera_rate:=15'), CAMERA_TYPES).values()) == {15.0}


def test_15_changes_nothing_but_the_update_rates():
    at_30 = urdf_of(*GAZEBO, 'color_camera_rate:=30')
    at_15 = urdf_of(*GAZEBO, 'color_camera_rate:=15')
    assert at_15.replace('<update_rate>15</update_rate>', '<update_rate>30</update_rate>') == \
        at_30.replace('<update_rate>15</update_rate>', '<update_rate>30</update_rate>')


@pytest.mark.parametrize('value', ['15', '30'])
def test_real_urdf_does_not_depend_on_it(value):
    assert urdf_of('hardware:=real', f'color_camera_rate:={value}') == urdf_of('hardware:=real')


@pytest.mark.parametrize('hardware', [GAZEBO, ('hardware:=real',)])
@pytest.mark.parametrize('value', ['20', '15.0', '0', 'fast', '-30'])
def test_other_values_stop_xacro(hardware, value):
    # ADR 0009: a typo must not silently pick a rate.
    result = run_xacro(*hardware, f'color_camera_rate:={value}')
    assert result.returncode != 0
    assert result.stdout == ''
    headline = result.stderr.splitlines()[0]
    assert "argument 'color_camera_rate' must be '15' or '30'" in headline
    assert value in headline
