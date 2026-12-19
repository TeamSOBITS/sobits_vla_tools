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

"""GripRemap: a model gripper value drives another hand's close..open states, and back."""

import pytest

from sobits_vla_deploy.action_executor import ActionExecutor
from sobits_vla_deploy.grip_remap import build_remaps

STATES = {'hand_left': {
    'close': {'a': -1.5707, 'b': -0.5, 'c': 1.5707},
    'open': {'a': -1.5707, 'b': 1.5707, 'c': 0.0},
}}


def _remap():
    return build_remaps(['hand_left'], ['left_right_finger_joint'], [-0.1], [0.7854],
                        STATES)['hand_left']


def test_ends_and_midpoint():
    r = _remap()
    assert r.to_joints(-0.1) == pytest.approx([-1.5707, -0.5, 1.5707])
    assert r.to_joints(0.7854) == pytest.approx([-1.5707, 1.5707, 0.0])
    mid = (-0.1 + 0.7854) / 2
    assert r.to_joints(mid) == pytest.approx([-1.5707, 0.53535, 0.78535])


def test_out_of_range_is_clamped():
    r = _remap()
    assert r.to_joints(2.0) == r.to_joints(0.7854)
    assert r.to_joints(-1.0) == r.to_joints(-0.1)


def test_round_trip_ignores_fixed_joints():
    r = _remap()
    for v in (-0.1, 0.2, 0.7854):
        measured = dict(zip(r.joints, r.to_joints(v)))
        measured['a'] = 3.0  # same in both states: no say in the fraction
        assert r.from_joints(measured) == pytest.approx(v)
    assert r.from_joints({'x': 0.0}) is None


def test_bad_config_raises():
    with pytest.raises(ValueError):
        build_remaps(['hand_left'], [], [0.0], [1.0], STATES)
    with pytest.raises(ValueError):
        build_remaps(['hand_right'], ['f'], [0.0], [1.0], STATES)
    limits = {'hand_left': {'close': {'a': 'lower'}, 'open': {'a': 'upper'}}}
    with pytest.raises(ValueError):
        build_remaps(['hand_left'], ['f'], [0.0], [1.0], limits)


class _Pub:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


class _Group:
    def __init__(self, remap):
        self.name, self.joints_ros, self.features = 'hand_left', remap.joints, [remap.feature]
        self.max_joint_delta, self.remap = 0.0, remap


def test_executor_sends_all_hand_joints():
    r = _remap()
    pub = _Pub()
    ex = ActionExecutor([_Group(r)], {'hand_left': pub}, None, [], 0, 0, 0, step_duration=None)
    cmd = {}
    ex.execute_action({'left_right_finger_joint': -0.1}, {}, cmd, now_msg=None)
    msg = pub.msgs[0]
    assert msg.joint_names == ['a', 'b', 'c']
    assert list(msg.points[0].positions) == pytest.approx([-1.5707, -0.5, 1.5707])
    assert cmd == {'left_right_finger_joint': -0.1}
