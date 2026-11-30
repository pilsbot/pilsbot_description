"""Tests for the GNSS antenna and IMU of pilsbot.urdf.xacro.

The robot publishes /fix in `gps` (nmea_navsat_driver's default frame, so
/fix in old bags matches) and /imu/data in `imu_link` (the BNO085 near the
rear axle), so both URDFs have these links. With hardware:=gazebo, Fortress's
NavSat (1 Hz) and IMU (100 Hz) sensors sit on them, noise-free and whatever
`cameras` says: pilsbot_simulation's relay adds the M8/BNO085 errors
(pilsbot/pilsbot_vscode_ws#41, pilsbot/pilsbot_description#13).
"""

import pathlib
import shutil
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest

# Never read: xacro only copies the path into the plugin's <parameters>.
GAZEBO = ('hardware:=gazebo', 'controller_overrides:=/nonexistent/controller_overrides.yaml')
CONFIGURATIONS = {
    'gazebo-cameras': (*GAZEBO, 'cameras:=true'),
    'gazebo-no-cameras': (*GAZEBO, 'cameras:=false'),
    'real': ('hardware:=real',),
}

# Placeholder poses from the spike (pilsbot/pilsbot_simulation#19), relative
# to base_link (the rear axle centre). TODO: measure on the robot, then
# update these with the URDF.
PLACEHOLDER_POSES = {
    'gps': ([0.30, 0.0, 0.40], [0.0, 0.0, 0.0]),
    'imu_link': ([0.05, 0.0, 0.10], [0.0, 0.0, 0.0]),
}

# gz topics (relative; pilsbot_simulation bridges and relays them to /fix and
# /imu/data), header frames and rates the simulation relies on.
SENSORS = {
    'navsat': {'type': 'navsat', 'link': 'gps', 'topic': 'navsat',
               'frame_id': 'gps', 'rate': 1.0},
    'imu': {'type': 'imu', 'link': 'imu_link', 'topic': 'imu',
            'frame_id': 'imu_link', 'rate': 100.0},
}


def run_xacro(*args):
    urdf = pathlib.Path(get_package_share_directory('pilsbot_description'),
                        'urdf', 'pilsbot.urdf.xacro')
    return subprocess.run([shutil.which('xacro'), str(urdf), *args],
                          capture_output=True, text=True, timeout=60)


@pytest.fixture(scope='module', params=sorted(CONFIGURATIONS))
def configuration(request):
    result = run_xacro(*CONFIGURATIONS[request.param])
    assert result.returncode == 0, result.stderr
    return request.param, ET.fromstring(result.stdout)


@pytest.fixture(scope='module', params=['true', 'false'])
def gazebo(request):
    result = run_xacro(*GAZEBO, f'cameras:={request.param}')
    assert result.returncode == 0, result.stderr
    return ET.fromstring(result.stdout)


def localisation_sensors(robot):
    """Return the GNSS and IMU sensors of the Gazebo block by name, with their <gazebo>."""
    return {s.get('name'): (g, s) for g in robot.findall('gazebo') for s in g.findall('sensor')
            if s.get('type') in ('navsat', 'imu')}


@pytest.mark.parametrize('link', sorted(PLACEHOLDER_POSES))
def test_link_is_fixed_to_base_link_at_its_placeholder_pose(configuration, link):
    _, robot = configuration
    assert link in {lk.get('name') for lk in robot.findall('link')}
    joints = [j for j in robot.findall('joint') if j.find('child').get('link') == link]
    assert len(joints) == 1
    joint = joints[0]
    # Fixed, so gz lumps the massless link into the chassis and keeps the
    # sensor at the link's pose (the spike: /fix within 3 mm of the antenna).
    assert joint.get('type') == 'fixed'
    assert joint.find('parent').get('link') == 'base_link'
    origin = joint.find('origin')
    xyz, rpy = PLACEHOLDER_POSES[link]
    assert [float(v) for v in origin.get('xyz').split()] == pytest.approx(xyz)
    assert [float(v) for v in origin.get('rpy').split()] == pytest.approx(rpy)


def test_placeholder_poses_are_marked_to_measure():
    source = pathlib.Path(get_package_share_directory('pilsbot_description'),
                          'urdf', 'pilsbot.urdf.xacro').read_text()
    for joint in ('gps_joint', 'imu_joint'):
        block = source[source.index(f'<joint name="{joint}"'):]
        block = block[:block.index('</joint>')]
        assert 'TODO: measure' in block, joint


def test_gnss_and_imu_sensors(gazebo):
    found = {name: {'type': s.get('type'), 'link': g.get('reference'),
                    'topic': s.findtext('topic'), 'frame_id': s.findtext('ignition_frame_id'),
                    'rate': float(s.findtext('update_rate'))}
             for name, (g, s) in localisation_sensors(gazebo).items()}
    assert found == SENSORS


def test_gnss_and_imu_sensors_are_always_on(gazebo):
    found = localisation_sensors(gazebo)
    assert set(found) == set(SENSORS)
    for _, sensor in found.values():
        assert sensor.findtext('always_on') == 'true'


def test_gnss_and_imu_sensors_have_no_noise(gazebo):
    # The relay adds the M8/BNO085 errors; NavSat noise in gz would be in
    # degrees (gz-sensors#325).
    found = localisation_sensors(gazebo)
    assert set(found) == set(SENSORS)
    for _, sensor in found.values():
        assert sensor.findall('.//noise') == []


def test_imu_orientation_is_relative_to_spawn(gazebo):
    # Like the BNO085's game rotation vector: no absolute heading.
    _, imu = localisation_sensors(gazebo)['imu']
    assert imu.findall('.//orientation_reference_frame') == []
