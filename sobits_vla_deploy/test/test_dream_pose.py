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


"""Pure tests for the Dream-1 route B adapter: TCP poses in and out, no dream import."""

import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from sobits_vla_deploy.dream_policy import black_frame, DreamPolicy  # noqa: E402
from sobits_vla_deploy.dream_pose import (  # noqa: E402
    ArmSide, embodiment_config, matrix_from_rot6, pose_embodiment_from_params,
    pose_from_transform, PoseEmbodiment, rot6_from_matrix, tool_rotation, transform,
    transform_from_pose,
)

pytest.importorskip('cv2')
Rotation = pytest.importorskip('scipy.spatial.transform').Rotation

HAND = ['f1', 'f2']
OPEN = [1.0, -1.0]
CLOSED = [0.0, 0.0]
EE_KEYS = [f'ee.left.{ax}' for ax in ('x', 'y', 'z', 'rx', 'ry', 'rz')]
KEYS = EE_KEYS + HAND + ['head_pan', 'x.vel']
BASE_IN_REF = transform([0.178, 0.079, 0.0], np.eye(3))
EE_POSE = [0.5, 0.2, 0.3, 0.1, -0.2, 0.3]


@pytest.fixture(autouse=True)
def _no_window_fill(monkeypatch):
    # These tests act on the first tick; the window-fill gate is tested in test_dream_policy.
    monkeypatch.setattr('sobits_vla_deploy.dream_policy.WINDOW_FILL_S', 0.0)


def _arm(**kw):
    base = {'ee': 'left', 'hand_features': HAND, 'hand_open': OPEN, 'hand_closed': CLOSED,
            'wrist_camera': 'wrist', 'base_frame': 'arm_left_base_link',
            'ee_frame': 'hand_left_end_effector_link', 'tcp_xyz': [0.0, 0.0, 0.1],
            'tcp_approach': [0.0, 0.0, 1.0], 'tcp_jaw': [1.0, 0.0, 0.0]}
    base.update(kw)
    return ArmSide(**base)


def _parked():
    return ArmSide(parked_pose=[0.2, 0.0, 0.3, 0.0, 0.0, 0.0])


def _embodiment(ready=True):
    emb = PoseEmbodiment({'left': _arm(), 'right': _parked()}, 'head', 'body_lift_link',
                         'dreamlabs/dream-1-beta')
    if ready:
        emb.ensure_frames(lambda ref, base: BASE_IN_REF if base == 'arm_left_base_link' else None)
    return emb


def _state(ee=EE_POSE):
    out = dict(zip(EE_KEYS, ee))
    out.update({'f1': 0.5, 'f2': -0.5, 'head_pan': 0.7, 'x.vel': 9.0})
    return out


def test_tool_rotation_matches_dream_metal_relabelling():
    r = tool_rotation([1.0, 0.0, 0.0], [0.0, 1.0, 0.0])
    assert np.allclose(r, [[0, 0, 1], [1, 0, 0], [0, 1, 0]])
    assert np.allclose(tool_rotation([0, 0, 2.0], [0.5, 0, 0.5]), np.eye(3))
    with pytest.raises(ValueError):
        tool_rotation([0, 0, 1.0], [0, 0, 2.0])


def test_rot6_roundtrip_is_first_two_columns():
    r = Rotation.from_rotvec([0.3, -0.2, 0.5]).as_matrix()
    rot6 = rot6_from_matrix(r)
    assert np.allclose(rot6, np.concatenate([r[:, 0], r[:, 1]]))
    assert np.allclose(matrix_from_rot6(rot6), r)


def test_transform_pose_roundtrip():
    assert np.allclose(pose_from_transform(transform_from_pose(EE_POSE)), EE_POSE)


def test_embodiment_config_lists_route_b_parts_in_order():
    cfg = embodiment_config()
    assert list(cfg['state']) == [
        'right_arm', 'right_gripper', 'right_grip', 'right_eef_xyz', 'right_eef_rot6',
        'left_arm', 'left_gripper', 'left_grip', 'left_eef_xyz', 'left_eef_rot6']
    assert cfg['state']['right_arm'] == [0, 6] and cfg['state']['left_eef_rot6'] == [28, 34]
    assert list(cfg['action']) == [
        'right_arm', 'right_grip', 'right_eef_xyz', 'right_eef_rot6',
        'left_arm', 'left_grip', 'left_eef_xyz', 'left_eef_rot6']
    assert cfg['video'] == {
        r: f'observation.images.{r}' for r in ('overhead', 'wrist_l', 'wrist_r')}


def test_validate_refuses_unmeasured_tcp_and_unparked_side():
    with pytest.raises(ValueError, match='dreamcli tcp'):
        _arm(tcp_xyz=[]).validate('left')
    with pytest.raises(ValueError, match='parked_pose'):
        ArmSide().validate('right')
    with pytest.raises(ValueError, match='hand_open'):
        _arm(hand_open=[1.0]).validate('left')
    with pytest.raises(ValueError, match='both empty'):
        PoseEmbodiment({'left': _parked(), 'right': _parked()}, 'head', 'ref', 'ck')


def test_policy_config_has_no_ik_and_other_embodiment():
    cfg = _embodiment().policy_config()
    assert 'ik' not in cfg and cfg['robot'] == 'other_embodiment'
    assert cfg['checkpoint'] == 'dreamlabs/dream-1-beta' and cfg['execution_horizon'] == 30
    assert cfg['timeout_ms'] == 45000
    assert _embodiment().cameras == {'overhead': 'head', 'wrist_r': '', 'wrist_l': 'wrist'}
    assert _embodiment().driven_features == EE_KEYS + HAND


def test_state_is_none_until_frames_and_ee_are_measured():
    emb = _embodiment(ready=False)
    assert emb.state(_state()) is None
    assert emb.ensure_frames(lambda ref, base: None) is False
    assert emb.ensure_frames(lambda ref, base: BASE_IN_REF) is True
    assert emb.state(_state(ee=[0.0] * 6)) is None


def test_state_sends_tcp_in_arm_base_frame_and_parked_side():
    parts = _embodiment().state(_state())
    expected = np.linalg.inv(BASE_IN_REF) @ transform_from_pose(EE_POSE) @ _arm().tool()
    assert np.allclose(parts['state.left_eef_xyz'], expected[:3, 3], atol=1e-6)
    assert np.allclose(parts['state.left_eef_rot6'], rot6_from_matrix(expected[:3, :3]), atol=1e-6)
    assert np.allclose(parts['state.left_arm'], np.zeros(6))
    assert parts['state.left_grip'][0] == pytest.approx(0.5)
    assert parts['state.left_gripper'][0] == pytest.approx(0.5)
    assert np.allclose(parts['state.right_eef_xyz'], [0.2, 0.0, 0.3])
    assert np.allclose(parts['state.right_eef_rot6'], [1, 0, 0, 0, 1, 0])
    assert parts['state.right_grip'][0] == 1.0
    assert all(v.dtype == np.float32 for v in parts.values())


def test_steps_invert_state_back_to_ee_pose_and_hand_joints():
    emb = _embodiment()
    parts = emb.state(_state())
    per_key = {
        'action.left_eef_xyz': np.tile(parts['state.left_eef_xyz'], (48, 1)),
        'action.left_eef_rot6': np.tile(parts['state.left_eef_rot6'], (48, 1)),
        'action.left_grip': np.full((48,), 0.25),
        'action.left_arm': None,
    }
    rows = emb.steps({'per_key': per_key}, {})
    assert len(rows) == 48
    assert np.allclose([rows[0][k] for k in EE_KEYS], EE_POSE, atol=1e-5)
    assert rows[0]['f1'] == pytest.approx(0.25) and rows[0]['f2'] == pytest.approx(-0.25)
    assert set(rows[0]) == set(EE_KEYS + HAND)
    with pytest.raises(RuntimeError):
        emb.steps({'per_key': {**per_key, 'action.left_eef_rot6': np.zeros((48, 5))}}, {})


class FakeClient:
    def __init__(self):
        self.calls = []
        self.policy_cfg = None

    def policy(self, cfg):
        self.policy_cfg = cfg

    def set_observation(self, frames, observation, timestamp=None):
        self.calls.append(('obs', frames, observation))

    def reset_episode(self):
        self.calls.append(('reset',))

    def get_action(self):
        self.calls.append(('act',))
        xyz = np.tile([0.3, 0.1, 0.2], (48, 1))
        rot6 = np.tile([1.0, 0, 0, 0, 1.0, 0], (48, 1))
        return {'q_r_chunk': None, 'q_l_chunk': None, 'per_key': {
            'action.left_eef_xyz': xyz, 'action.left_eef_rot6': rot6,
            'action.left_grip': np.ones(48), 'action.left_arm': None,
            'action.right_eef_xyz': xyz, 'action.right_eef_rot6': rot6,
            'action.right_grip': np.ones(48), 'action.right_arm': None}}


def test_policy_runs_route_b_end_to_end():
    client = FakeClient()
    policy = DreamPolicy(_embodiment(), KEYS, 48, client=client)
    policy.connect()
    assert 'ik' not in client.policy_cfg
    rng = np.random.default_rng(0)
    images = {'head': rng.integers(0, 255, (480, 640, 3), np.uint8),
              'wrist': rng.integers(0, 255, (480, 640, 3), np.uint8)}
    assert policy.observe(images, _state(ee=[0.0] * 6)) is False  # EE never measured
    assert policy.observe(images, _state()) is False  # first tick is kept for the reset
    steps, _, _ = policy.predict({}, _state())
    obs = client.calls[1][2]
    assert client.calls[0] == ('reset',)
    assert set(obs) == {'prompt', *(f'state.{k}' for k in embodiment_config()['state'])}
    assert client.calls[1][1]['video.wrist_r'] == black_frame()
    assert len(steps) == 48 and set(steps[0]) == set(KEYS)
    assert steps[0]['head_pan'] == 0.7 and steps[0]['x.vel'] == 0.0
    expected = BASE_IN_REF @ transform([0.3, 0.1, 0.2], np.eye(3)) @ np.linalg.inv(_arm().tool())
    assert np.allclose([steps[0][k] for k in EE_KEYS], pose_from_transform(expected), atol=1e-6)


def _params(**side_overrides):
    def side(ee, hand, wrist, base):
        return SimpleNamespace(
            ee=ee, hand_group=hand, wrist_camera=wrist, base_frame=base,
            hand_open=OPEN, hand_closed=CLOSED, tcp_xyz=[0.0, 0.0, 0.1],
            tcp_approach=[0.0, 0.0, 1.0], tcp_jaw=[1.0, 0.0, 0.0], parked_pose=[0.0])
    left = side('left', 'hand_left', 'wrist', 'arm_left_base_link')
    right = side('right', 'hand_right', '', 'arm_right_base_link')
    for key, value in side_overrides.items():
        setattr(right, key, value)
    return SimpleNamespace(checkpoint='ck', scene_camera='head', left=left, right=right)


GROUPS = {'hand_left': HAND, 'hand_right': ['g1', 'g2']}
CAMS = ['head', 'wrist']
EE_SPECS = {'left': ('hand_left_end_effector_link', 'body_lift_link'),
            'right': ('hand_right_end_effector_link', 'body_lift_link')}


def test_params_build_both_arms():
    emb = pose_embodiment_from_params(_params(), GROUPS, ['head', 'wrist'], EE_SPECS, 20.0, 30)
    assert emb.reference_frame == 'body_lift_link' and emb.row_hz == 20.0
    assert emb.sides['right'].hand_features == ['g1', 'g2']
    assert emb.sides['right'].ee_frame == 'hand_right_end_effector_link'
    assert emb.driven_features[:6] == [k.replace('left', 'right') for k in EE_KEYS]


def test_params_refuse_unknown_names_and_unmeasured_tcp():
    with pytest.raises(ValueError, match='servo-driven'):
        pose_embodiment_from_params(_params(ee='arm'), GROUPS, ['head', 'wrist'], EE_SPECS, 20, 30)
    with pytest.raises(ValueError, match='hand_group'):
        pose_embodiment_from_params(_params(hand_group='x'), GROUPS, CAMS, EE_SPECS, 20, 30)
    with pytest.raises(ValueError, match='dreamcli tcp'):
        pose_embodiment_from_params(_params(tcp_xyz=[0.0]), GROUPS, CAMS, EE_SPECS, 20, 30)
    with pytest.raises(ValueError, match='reference frame'):
        specs = {**EE_SPECS, 'right': ('hand_right_end_effector_link', 'other')}
        pose_embodiment_from_params(_params(), GROUPS, ['head', 'wrist'], specs, 20, 30)
    parked = pose_embodiment_from_params(
        _params(ee='', parked_pose=[0.2, 0, 0.3, 0, 0, 0]), GROUPS, CAMS, EE_SPECS, 20, 30)
    assert not parked.sides['right'].enabled and parked.driven_features == EE_KEYS + HAND


class RecordingSmoother:
    """Stands in for dream.smoothing.SeamSmoother: records the call, shifts x by 1 cm."""

    def __init__(self):
        self.calls, self.resets = [], 0

    def reset(self):
        self.resets += 1

    def smooth(self, observation, action, sent_s, rtt_s):
        self.calls.append((observation, action, rtt_s))
        out = {}
        for key, rows in action.items():
            rows = np.array(rows, dtype=float)
            rows[:, 0] += 0.01
            rows[:, 9] = 1.5  # out-of-range grip is clipped on the way back
            out[key] = rows.tolist()
        return out


def test_smooth_packs_driven_side_anchored_on_the_sent_pose():
    smoother = RecordingSmoother()
    emb = PoseEmbodiment({'left': _arm(), 'right': _parked()}, 'head', 'body_lift_link',
                         'dreamlabs/dream-1-beta', smoother=smoother)
    emb.ensure_frames(lambda ref, base: BASE_IN_REF if base == 'arm_left_base_link' else None)
    sent = emb.state(_state())
    action = FakeClient().get_action()
    out = emb.smooth(action, sent, 0.8)
    anchors, chunks, rtt = smoother.calls[0]
    assert rtt == 0.8 and set(chunks) == {'left_pose'}  # the parked right side is not smoothed
    assert np.allclose(anchors['state.left_pose'][:3], sent['state.left_eef_xyz'])
    assert np.allclose(anchors['state.left_pose'][3:], sent['state.left_eef_rot6'])
    assert np.asarray(chunks['left_pose']).shape == (48, 10)
    per_key = out['per_key']
    assert np.allclose(per_key['action.left_eef_xyz'][0], [0.31, 0.1, 0.2])
    assert np.allclose(per_key['action.left_grip'], 1.0)
    assert per_key['action.right_eef_xyz'] is action['per_key']['action.right_eef_xyz']
    emb.reset()
    assert smoother.resets == 1


def test_smooth_with_the_dream_library_joins_onto_the_previous_plan():
    smoothing = pytest.importorskip('dream.smoothing')
    emb = PoseEmbodiment({'left': _arm(), 'right': _parked()}, 'head', 'body_lift_link',
                         'dreamlabs/dream-1-beta', row_hz=20.0,
                         smoother=smoothing.SeamSmoother(20.0, pose_keys={
                             'left_pose': 'state.left_pose', 'right_pose': 'state.right_pose'}))
    rng = np.random.default_rng(1)

    def chunk(x0):
        xyz = np.column_stack([x0 + 0.002 * np.arange(48), np.full(48, 0.1), np.full(48, 0.2)])
        xyz += rng.normal(0, 0.002, xyz.shape)  # per-row jitter the filter removes
        rot6 = np.tile([1.0, 0, 0, 0, 1.0, 0], (48, 1))
        return {'per_key': {'action.left_eef_xyz': xyz, 'action.left_eef_rot6': rot6,
                            'action.left_grip': np.ones(48)}}

    first = chunk(0.30)
    sent = {'state.left_eef_xyz': first['per_key']['action.left_eef_xyz'][0],
            'state.left_eef_rot6': [1.0, 0, 0, 0, 1.0, 0]}
    smoothed = emb.smooth(first, sent, 0.0)['per_key']['action.left_eef_xyz']
    raw = first['per_key']['action.left_eef_xyz']
    assert np.abs(np.diff(smoothed[:, 0], 2)).mean() < np.abs(np.diff(raw[:, 0], 2)).mean()
    # Next chunk starts 5 cm off the plan's row 20; the join lands the clock row (0.5 s x 20 Hz)
    # on the old motion instead of stepping there.
    sent = {'state.left_eef_xyz': smoothed[10], 'state.left_eef_rot6': [1.0, 0, 0, 0, 1.0, 0]}
    second = emb.smooth(chunk(0.35 + 0.002 * 10), sent, 0.5)['per_key']['action.left_eef_xyz']
    assert abs(second[10, 0] - smoothed[20, 0]) < 0.01
