# Copyright (c) 2026, Team SOBITS
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
# * Redistributions of source code must retain the above copyright notice, this
#   list of conditions and the following disclaimer.
#
# * Redistributions in binary form must reproduce the above copyright notice,
#   this list of conditions and the following disclaimer in the documentation
#   and/or other materials provided with the distribution.
#
# * Neither the name of the copyright holder nor the names of its
#   contributors may be used to endorse or promote products derived from this
#   software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
# DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
# FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
# DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
# SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
# OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

"""Robot-agnostic pieces of the scripted runner: configs per robot, diff-drive base."""

import math
import os

import numpy as np
import pytest
from sobits_vla_scripted.base_drive import (BaseDriver, diff_heading, DiffDriveDriver,
                                            make_driver)
from sobits_vla_scripted.pick_place_task import PickPlaceTask
from sobits_vla_scripted.run_pick import load_yaml, recording_config
from sobits_vla_scripted.transforms import make_T, rpy_to_mat, yaw_of

CFG = os.path.join(os.path.dirname(__file__), '..', 'config')


def _cfg(*names):
    return load_yaml(','.join(os.path.join(CFG, n) for n in names))


@pytest.mark.parametrize('robot,node,mirrored', [
    ('sobit_home_isaac.yaml', '/sobit_home/vla_rosbag_collection',
     {'head_position_controller', 'body_position_controller', 'arm_left_position_controller',
      'hand_left_position_controller'}),
    ('sobit_light_isaac.yaml', '/sobit_light/vla_rosbag_collection',
     {'head_position_controller', 'arm_position_controller', 'hand_position_controller'}),
])
def test_recording_follows_the_robot(robot, node, mirrored):
    """Collection node and mirrored controllers come from the robot config."""
    rec = recording_config(_cfg(robot), _cfg('task_tomato_s7.yaml'))
    assert rec['collection_node'] == node
    assert set(rec['mirror_controllers']) == mirrored
    assert rec['task_name'] == 'Throw the tomato can into the trash bin'


def test_recording_default_from_namespace_and_controllers():
    """Without a recording block: namespace node, head + arm groups + hand mirrored."""
    rc = _cfg('sobit_home_isaac.yaml')
    rc.pop('recording', None)
    rec = recording_config(rc, {})
    assert rec['collection_node'] == '/sobit_home/vla_rosbag_collection'
    # head, arm groups (arm_left, body via arm_left_body), hand: SOBIT HOME's four mirrors
    assert set(rec['mirror_controllers']) == {
        'head_position_controller', 'arm_left_position_controller',
        'body_position_controller', 'hand_left_position_controller'}


def test_light_overlay_keeps_the_task():
    """The SOBIT LIGHT overlay changes geometry only, not the task."""
    base = _cfg('task_tomato_s7.yaml')
    light = _cfg('task_tomato_s7.yaml', 'task_tomato_s7_light.yaml')
    assert light['phases'] == base['phases']
    assert light['recording']['task_name'] == base['recording']['task_name']
    assert light['release_base']['target'] == 'bin'
    assert light['grasp']['retreat_by_base'] is True
    assert light['object']['pose'][2] < 0.5          # lowest board
    assert 'lift' not in _cfg('sobit_light_isaac.yaml')['arm']


@pytest.mark.parametrize('dx,dy,yaw,rev,heading,sgn', [
    (1.0, 0.0, 0.0, 0.8, 0.0, 1.0),                  # ahead: forward
    (-0.3, 0.0, 0.0, 0.8, 0.0, -1.0),                # close behind: back up, keep heading
    (-2.0, 0.0, 0.0, 0.8, math.pi, 1.0),             # far behind: turn around
    (0.0, -0.5, -math.pi / 2, 0.8, -math.pi / 2, 1.0),
])
def test_diff_heading(dx, dy, yaw, rev, heading, sgn):
    """Close points behind are backed into, far ones turned toward."""
    h, s = diff_heading(dx, dy, yaw, rev)
    assert s == sgn
    assert math.isclose(math.cos(h), math.cos(heading), abs_tol=1e-9)
    assert math.isclose(math.sin(h), math.sin(heading), abs_tol=1e-9)


def test_diff_heading_side_point_is_turned_to():
    """A point 90.5 deg off the heading is driven to forward when reverse_angle is 135 deg."""
    yaw = -math.pi / 2
    dx, dy = 0.692, 0.006
    assert diff_heading(dx, dy, yaw, 0.8)[1] == -1.0                       # default 90 deg
    h, s = diff_heading(dx, dy, yaw, 0.8, math.radians(135))
    assert s == 1.0 and abs(h) < 0.05


def test_make_driver_kind():
    """base.kind picks the driver class."""
    class _Pub:
        def publish(self, msg):
            pass

    class _Node:
        def create_publisher(self, *a, **k):
            return _Pub()

    class _Sn:
        node = _Node()
    assert type(make_driver(_Sn(), None, {'cmd_vel': 'x'}, None)) is BaseDriver
    assert type(make_driver(_Sn(), None, {'cmd_vel': 'x', 'kind': 'diff_drive'},
                            None)) is DiffDriveDriver
    with pytest.raises(ValueError):
        make_driver(_Sn(), None, {'cmd_vel': 'x', 'kind': 'tracked'}, None)


def test_final_stage_never_idles_off_goal():
    """Position held, yaw just outside tolerance: rotate (final would command nothing)."""
    tol_xy, tol_yaw = 0.01, math.radians(1.0)
    st = BaseDriver._stage('final', 0.006, math.radians(1.05), 0.1, tol_xy, tol_yaw)
    assert st == 'rotate'
    assert BaseDriver._stage('final', 0.02, math.radians(1.05), 0.1, tol_xy, tol_yaw) == 'final'


def test_base_back_keeps_heading():
    """Backing out moves along -x of the base, heading unchanged."""
    T = make_T((1.0, 2.0, 0.0), rpy_to_mat(0.0, 0.0, -math.pi / 2))
    B = PickPlaceTask.base_back(T, 0.2)
    np.testing.assert_allclose(B[:3, 3], [1.0, 2.2, 0.0], atol=1e-9)   # facing -y: back is +y
    assert math.isclose(yaw_of(B), -math.pi / 2)


def test_off_limits_rejects_flipped_wrist():
    """A solution with a joint at its limit is rejected only when a margin is configured."""
    class _Urdf:
        limits = {'roll': (-math.pi, math.pi), 'pitch': (-2.45, 1.46)}

    class _Mc:
        urdf = _Urdf()

    class _Task:
        mc = _Mc()
        rc = {'arm': {'ik_limit_margin': 0.15}}

        def _group_joints(self, group):
            return ['roll', 'pitch']
    t = _Task()
    flipped = {'roll': -3.14, 'pitch': -0.67}
    normal = {'roll': 0.0, 'pitch': -2.31}     # shoulder near its limit: not a full-turn joint
    assert not PickPlaceTask.off_limits(t, flipped, 'arm')
    assert PickPlaceTask.off_limits(t, normal, 'arm')
    t.rc = {'arm': {}}
    assert PickPlaceTask.off_limits(t, flipped, 'arm')
    t.rc = {'arm': {'ik_joint_max': {'roll': 2.0}}}
    assert not PickPlaceTask.off_limits(t, {'roll': 2.97, 'pitch': -0.67}, 'arm')
    assert PickPlaceTask.off_limits(t, normal, 'arm')
