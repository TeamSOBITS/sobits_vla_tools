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


"""Pure tests for the Dream-1 backend: a recording stand-in client, no network, no dream import."""

import base64
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from sobits_vla_deploy.dream_policy import (  # noqa: E402
    black_frame, dream_bundle, DreamConfig, DreamPolicy, embodiment_config,
    encode_frame, grip_from_joints, joints_from_grip, policy_config,
)
from sobits_vla_deploy.fake_policy import FakeBundle  # noqa: E402

cv2 = pytest.importorskip('cv2')

ARM = ['j1', 'j2', 'j3']
HAND = ['f1', 'f2']
OPEN = [1.0, -1.0]
CLOSED = [0.0, 0.0]
KEYS = ARM + HAND + ['head_pan', 'x.vel']


class DreamServerError(Exception):
    def __init__(self, reason, retry_after_s=0.0, retryable=True):
        super().__init__(reason)
        self.reason = reason
        self.retry_after_s = retry_after_s
        self.retryable = retryable


class DreamSessionExpired(Exception):
    pass


class DreamAuthError(Exception):
    retryable = False


class FakeClient:
    def __init__(self, rows=48, fail=()):
        self.calls = []
        self.rows = rows
        self.fail = list(fail)
        self.policy_cfg = None

    def policy(self, cfg):
        self.policy_cfg = cfg

    def set_observation(self, frames, observation, timestamp=None):
        self.calls.append(('obs', frames, observation, timestamp))

    def reset_episode(self):
        self.calls.append(('reset',))

    def get_action(self):
        self.calls.append(('act',))
        if self.fail:
            raise self.fail.pop(0)
        chunk = np.tile(np.arange(len(ARM) + 1, dtype=float), (self.rows, 1))
        chunk[:, -1] = 0.5
        return {'q_r_chunk': chunk, 'q_l_chunk': np.zeros_like(chunk), 'per_key': {}}

    def close(self):
        self.calls.append(('close',))


def _cfg(**kw):
    base = {'checkpoint': 'dreamlabs/dream-1-beta', 'arm_file': 'arm.json', 'arm_features': ARM,
            'hand_features': HAND, 'hand_open': OPEN, 'hand_closed': CLOSED,
            'scene_camera': 'head', 'wrist_camera': 'wrist'}
    base.update(kw)
    return DreamConfig(**base)


@pytest.fixture(autouse=True)
def _no_window_fill(monkeypatch):
    # Most tests act on the first tick; the window-fill gate has tests of its own.
    monkeypatch.setattr('sobits_vla_deploy.dream_policy.WINDOW_FILL_S', 0.0)


def _policy(client=None, **kw):
    policy = DreamPolicy(_cfg(**kw), KEYS, 48, client=client or FakeClient())
    policy.connect()
    return policy


def _images(seed=0):
    rng = np.random.default_rng(seed)
    return {'head': rng.integers(0, 255, (480, 640, 3), np.uint8),
            'wrist': rng.integers(0, 255, (480, 640, 3), np.uint8)}


def test_encode_frame_is_320x176_jpeg_from_4x3():
    jpeg = base64.b64decode(encode_frame(_images()['head']))
    img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    assert img.shape == (176, 320, 3)
    assert not encode_frame(_images()['head']).startswith('data:')


def test_encode_frame_keeps_rgb_order():
    red = np.zeros((360, 640, 3), np.uint8)
    red[..., 0] = 255
    jpeg = np.frombuffer(base64.b64decode(encode_frame(red)), np.uint8)
    img = cv2.imdecode(jpeg, cv2.IMREAD_COLOR)
    assert img[88, 160, 2] > 200 and img[88, 160, 0] < 50  # BGR decode: red in channel 2


def test_grip_mapping_roundtrip_and_clamp():
    assert grip_from_joints(CLOSED, CLOSED, OPEN) == 0.0
    assert grip_from_joints(OPEN, CLOSED, OPEN) == 1.0
    assert grip_from_joints([0.5, -0.5], CLOSED, OPEN) == pytest.approx(0.5)
    assert grip_from_joints([2.0, -2.0], CLOSED, OPEN) == 1.0
    assert joints_from_grip(0.25, CLOSED, OPEN) == [0.25, -0.25]
    assert joints_from_grip(7.0, CLOSED, OPEN) == OPEN
    assert grip_from_joints([0.0], [0.0], [0.0]) == 1.0


def test_embodiment_config_layout_matches_docs():
    emb = embodiment_config(6)
    assert emb['state']['right_arm'] == [0, 6] and emb['state']['right_grip'] == [6, 7]
    assert emb['state']['right_eef_xyz'] == [7, 10] and emb['state']['right_eef_rot6'] == [10, 16]
    assert emb['state']['left_arm'] == [16, 22] and emb['state']['left_eef_rot6'] == [26, 32]
    assert emb['video'] == {'overhead': 'observation.images.overhead',
                            'wrist_l': 'observation.images.wrist_l',
                            'wrist_r': 'observation.images.wrist_r'}


def test_policy_config_takes_route_a():
    cfg = policy_config(_cfg(row_hz=20.0, execution_horizon=30))
    assert cfg['ik'] == {'arm': 'arm.json', 'head': 'eef'}
    assert cfg['timeout_ms'] == 45000
    assert cfg['checkpoint'] == 'dreamlabs/dream-1-beta' and cfg['action_hz'] == 20.0
    assert 'robot' not in cfg and cfg['embodiment']['state']['right_arm'] == [0, 3]


def test_config_rejects_wrong_hand_lengths_and_fills_parked():
    with pytest.raises(ValueError):
        _cfg(hand_open=[1.0])
    with pytest.raises(ValueError):
        _cfg(parked_joints=[0.0])
    assert _cfg().parked_joints == [0.0, 0.0, 0.0]


def test_observation_keys_right_arm_parked_left_black_wrist_l():
    policy = _policy(parked_joints=[0.1, 0.2, 0.3])
    policy.update_task_label('put the cup on the plate')
    state = {'j1': 1.0, 'j2': 2.0, 'j3': 3.0, 'f1': 1.0, 'f2': -1.0}
    frames, obs = policy.observation(_images(), state)
    assert set(frames) == {'video.overhead', 'video.wrist_r', 'video.wrist_l'}
    assert frames['video.wrist_l'] == black_frame() and frames['video.wrist_r'] != black_frame()
    assert obs['prompt'] == 'put the cup on the plate'
    assert obs['state.right_arm'].tolist() == [1.0, 2.0, 3.0]
    assert obs['state.right_grip'].tolist() == [1.0]
    assert obs['state.left_arm'].tolist() == pytest.approx([0.1, 0.2, 0.3])
    assert obs['state.left_grip'].tolist() == [1.0]
    assert not any(k.startswith('state.') and 'eef' in k for k in obs)
    assert 'embodiment' not in obs


def test_missing_wrist_camera_sends_black_not_scene():
    frames, _ = _policy(wrist_camera='').observation(_images(), {})
    assert frames['video.wrist_r'] == black_frame() and frames['video.overhead'] != black_frame()


def test_observe_before_first_predict_is_held_then_episode_opens_with_it():
    client = FakeClient()
    policy = _policy(client)
    assert policy.observe(_images(1), {}) is False  # reset pending: kept for _begin_episode
    assert client.calls == []
    steps, raw, delay = policy.predict({}, {})
    assert [c[0] for c in client.calls] == ['reset', 'obs', 'act'] and raw is None and delay == 0
    assert len(steps) == 48
    assert policy.observe(_images(2), {}) is True
    assert client.calls[-1][0] == 'obs'


def test_observe_skips_stale_frames():
    client = FakeClient()
    policy = _policy(client)
    policy.observe(_images(), {})
    policy.predict({}, {})
    images = _images(3)
    assert policy.observe(images, {}) is True
    assert policy.observe(images, {}) is False  # same arrays: no new frame, nothing sent
    assert policy.observe({'head': None, 'wrist': None}, {}) is False


def test_predict_without_any_tick_returns_empty():
    policy = _policy()
    assert policy.predict({}, {}) == ([], None, 0)


def test_chunk_to_steps_maps_joints_grip_and_holds_the_rest():
    policy = _policy()
    policy.observe(_images(), {})
    steps, _, _ = policy.predict({}, {'head_pan': 0.7, 'x.vel': 9.0, 'j1': 5.0})
    assert len(steps) == 48
    assert steps[0]['j1'] == 0.0 and steps[0]['j2'] == 1.0 and steps[0]['j3'] == 2.0
    assert steps[0]['f1'] == pytest.approx(0.5) and steps[0]['f2'] == pytest.approx(-0.5)
    assert steps[0]['head_pan'] == 0.7 and steps[0]['x.vel'] == 0.0
    assert set(steps[0]) == set(KEYS)
    steps[0]['j1'] = 9.0
    assert steps[1]['j1'] == 0.0


def test_chunk_is_cut_to_actions_per_chunk():
    policy = DreamPolicy(_cfg(), KEYS, 10, client=FakeClient(rows=48))
    policy.connect()
    policy.observe(_images(), {})
    assert len(policy.predict({}, {})[0]) == 10


def test_bad_chunk_shape_raises():
    policy = _policy()
    with pytest.raises(RuntimeError):
        policy.chunk_to_steps({'q_r_chunk': np.zeros((48, 2))}, {})


def test_retryable_error_yields_empty_then_recovers(monkeypatch):
    monkeypatch.setattr('sobits_vla_deploy.dream_policy.MAX_RETRY_SLEEP_S', 0.0)
    client = FakeClient(fail=[DreamServerError('pool_warming', retry_after_s=30.0),
                              DreamSessionExpired(), DreamServerError('rate_limited', 0.7)])
    policy = _policy(client)
    policy.observe(_images(), {})
    for _ in range(3):
        assert policy.predict({}, {}) == ([], None, 0)
    assert len(policy.predict({}, {})[0]) == 48


def test_model_error_stops_after_three_in_a_row(monkeypatch):
    monkeypatch.setattr('sobits_vla_deploy.dream_policy.MAX_RETRY_SLEEP_S', 0.0)
    client = FakeClient(fail=[DreamServerError('error', 1.0)] * 5)
    policy = _policy(client)
    policy.observe(_images(), {})
    for _ in range(3):
        assert policy.predict({}, {}) == ([], None, 0)
    with pytest.raises(DreamServerError):
        policy.predict({}, {})
    with pytest.raises(DreamServerError):  # latched: no further call reaches the model
        policy.predict({}, {})
    assert sum(1 for c in client.calls if c[0] == 'act') == 4


def test_non_retryable_error_raises_and_latches():
    client = FakeClient(fail=[DreamAuthError('bad key')])
    policy = _policy(client)
    policy.observe(_images(), {})
    with pytest.raises(DreamAuthError):
        policy.predict({}, {})
    assert policy.observe(_images(1), {}) is False
    with pytest.raises(DreamAuthError):
        policy.predict({}, {})


def test_task_change_and_reset_start_a_new_episode():
    client = FakeClient()
    policy = _policy(client)
    policy.observe(_images(), {})
    policy.predict({}, {})
    policy.update_task_label('put the cup back')
    policy.observe(_images(4), {})  # held, not sent to the old episode
    assert client.calls[-1][0] == 'act'
    policy.predict({}, {})
    assert [c[0] for c in client.calls[-3:]] == ['reset', 'obs', 'act']
    assert client.calls[-2][2]['prompt'] == 'put the cup back'
    policy.reset()
    policy.predict({}, {})
    assert client.calls[-3][0] == 'reset'


def test_close_closes_client_and_stops_observing():
    client = FakeClient()
    policy = _policy(client)
    policy.close()
    assert client.calls[-1] == ('close',)
    assert policy.observe(_images(), {}) is False


def test_bundle_matches_fake_bundle_fields():
    bundle = dream_bundle(_cfg(), KEYS, 48, client=FakeClient())
    assert isinstance(bundle, FakeBundle) and isinstance(bundle.policy, DreamPolicy)
    assert bundle.model_action_feature_names == KEYS and not bundle.rtc_enabled
    assert bundle.policy.hold_features == ['head_pan', 'x.vel']
    assert bundle.policy.client.policy_cfg is None  # connect() is the node's call, after wiring


def test_tick_carries_the_scene_camera_stamp():
    client = FakeClient()
    policy = _policy(client)
    policy.observe(_images(), {}, {'head': 12.5, 'wrist': 12.4})
    policy.predict({}, {})
    assert client.calls[1][3] == 12.5  # the episode opens with the held tick's capture time
    policy.observe(_images(1), {}, {'head': 12.6, 'wrist': 12.6})
    assert client.calls[-1][3] == 12.6
    policy.observe(_images(2), {}, {'head': 0.0})  # unstamped: the client times it itself
    assert client.calls[-1][3] > 1000.0 or client.calls[-1][3] != 0.0


def test_first_call_waits_for_a_full_window(monkeypatch):
    monkeypatch.setattr('sobits_vla_deploy.dream_policy.WINDOW_FILL_S', 1.8)
    client = FakeClient()
    policy = _policy(client)
    policy.observe(_images(), {}, {'head': 100.0})
    assert policy.predict({}, {}) == ([], None, 0)  # episode opened, one frame kept: wait
    assert [c[0] for c in client.calls] == ['reset', 'obs']
    for i, t in enumerate((100.5, 101.0, 101.5), 1):
        policy.observe(_images(i), {}, {'head': t})
        assert policy.predict({}, {}) == ([], None, 0)
    policy.observe(_images(9), {}, {'head': 102.0})
    assert len(policy.predict({}, {})[0]) == 48
    assert sum(1 for c in client.calls if c[0] == 'act') == 1
    policy.reset()  # a new episode fills its window again
    policy.observe(_images(10), {}, {'head': 200.0})
    assert policy.predict({}, {}) == ([], None, 0)


def test_refill_due_follows_the_client_else_waits_for_the_chunk():
    client = FakeClient()
    client.refill_due = lambda executed, remaining: executed >= 30
    assert _policy(client).refill_due(30, 18) is True
    assert _policy(client).refill_due(10, 38) is False
    assert _policy(FakeClient()).refill_due(10, 5) is False
    assert _policy(FakeClient()).refill_due(48, 0) is True


def test_round_trip_is_timed_on_the_given_clock():
    seen = []

    class Emb:
        cameras = {'overhead': 'head', 'wrist_r': 'wrist', 'wrist_l': ''}
        driven_features = list(KEYS)

        def policy_config(self):
            return {}

        def state(self, state_vector):
            return {'state.right_eef_xyz': [0.0, 0.0, 0.0]}

        def smooth(self, action, observation, rtt_s):
            seen.append((observation, rtt_s))
            return action

        def steps(self, action, state_vector):
            return []

    ticks = iter([10.0, 10.6])  # sim seconds before and after get_action
    policy = DreamPolicy(Emb(), KEYS, 48, client=FakeClient(), now_fn=lambda: next(ticks))
    policy.connect()
    policy.observe(_images(), {})
    policy.predict({}, {})
    assert seen and abs(seen[0][1] - 0.6) < 1e-9
    assert seen[0][0]['state.right_eef_xyz'] == [0.0, 0.0, 0.0]
