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
"""Targets in the odometry frame (ee_servo.tracker: wbc) and the demo replay that tests them."""

import os
import sys
import threading
import types

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from sobits_vla_deploy.action_chunk_buffer import ActionChunkBuffer  # noqa: E402
from sobits_vla_deploy.inference_engine import InferenceEngine  # noqa: E402
from sobits_vla_deploy.launch_helpers import wbc_launch_arguments  # noqa: E402
from sobits_vla_deploy.odom_targets import OdomTargets, pose_matrix, pose_values  # noqa: E402
from sobits_vla_deploy.replay_policy import ReplayPolicy  # noqa: E402

AXES = ('x', 'y', 'z', 'rx', 'ry', 'rz')


def _base(x, y, yaw):
    return pose_matrix([x, y, 0.5, 0.0, 0.0, yaw], 'rotvec')


class _Buffer:
    """TF buffer with one moving transform."""

    def __init__(self, T, lift=0.0):
        self.T = T
        self.lift = pose_matrix([0.0, 0.0, -lift, 0.0, 0.0, 0.0], 'rotvec')

    def lookup_transform(self, target, source, when):
        if self.T is None:
            raise RuntimeError('no transform')
        T = self.T if source == 'body_lift_link' else self.T @ self.lift
        assert target == 'odom'
        q = Rotation.from_matrix(T[:3, :3]).as_quat()
        return types.SimpleNamespace(transform=types.SimpleNamespace(
            translation=types.SimpleNamespace(x=T[0, 3], y=T[1, 3], z=T[2, 3]),
            rotation=types.SimpleNamespace(x=q[0], y=q[1], z=q[2], w=q[3])))


def _targets(buffer, rotation='rotvec'):
    return OdomTargets(['left', 'right'], 'body_lift_link', 'odom', rotation, buffer)


def _step(values, arm='right'):
    return dict(zip([f'ee.{arm}.{a}' for a in AXES], values))


@pytest.mark.parametrize('rotation', ['rotvec', 'rpy'])
def test_round_trip_and_untouched_keys(rotation):
    axes = AXES if rotation == 'rotvec' else ('x', 'y', 'z', 'roll', 'pitch', 'yaw')
    targets = _targets(_Buffer(_base(1.0, -2.0, 0.7)), rotation)
    values = dict(zip([f'ee.left.{a}' for a in axes], [0.4, 0.2, 0.1, 0.1, -0.3, 0.5]))
    values['finger'] = 0.3
    there = targets.to_odom(values)
    assert there['finger'] == 0.3
    assert there['ee.left.x'] == pytest.approx(
        1.0 + 0.4 * np.cos(0.7) - 0.2 * np.sin(0.7))
    assert targets.to_reference(there) == pytest.approx(values)


def test_without_tf_nothing_is_converted():
    targets = _targets(_Buffer(None))
    assert targets.anchor() is None
    assert targets.to_odom({}) is None


def test_chunk_keeps_the_pose_of_its_observation_while_the_base_moves():
    """The base drives during inference: the targets must not move with it."""
    buffer = _Buffer(_base(0.0, 0.0, 0.0))
    targets, chunks = _targets(buffer), ActionChunkBuffer('newest')
    done = threading.Event()

    def predict(obs, state):
        buffer.T = _base(0.5, 0.3, 0.4)
        done.set()
        return [_step([0.6, -0.2, 0.3, 0.0, 0.0, 0.0])] * 4, None, 0

    engine = InferenceEngine(
        policy=None, model_device='cpu', model_use_amp=False, control_hz=10.0,
        actions_per_chunk=4, chunk_size_threshold=0.5, async_enabled=True,
        single_step_mode=False, rtc_enabled=False, rtc_inference_delay=0, preprocessor=None,
        postprocessor=None, expected_state_dim=None, model_action_feature_names=None,
        model_use_relative_actions=False, joint_features=[], mobile_base_features=[],
        predict_fn=predict, anchor_fn=targets.anchor)
    import rclpy
    rclpy.init()
    try:
        obs = types.SimpleNamespace(state_vector={}, snapshot_observation=lambda *a: {'o': 1})
        engine.start(obs, chunks, None)
        engine.update_play_enabled(True)
        assert done.wait(5.0)
        for _ in range(100):
            if chunks.size():
                break
            threading.Event().wait(0.02)
        step = chunks.pop()
    finally:
        engine.stop()
        rclpy.shutdown()
    assert [step[f'ee.right.{a}'] for a in 'xyz'] == pytest.approx([0.6, -0.2, 0.8])


def _replay(buffer, clock, **kw):
    n = 21
    columns = {f'ee.right.{a}': np.zeros(n) for a in AXES}
    columns['ee.right.x'] = np.linspace(0.4, 1.4, n)
    columns['finger'] = np.linspace(0.0, 1.0, n)
    options = {'approach_s': 0.0, 'latency_s': 0.0, **kw}
    return ReplayPolicy(
        columns, 10.0, ['finger', 'other', *(f'ee.right.{a}' for a in AXES)], 5, 10.0, 'rotvec',
        now_fn=lambda: clock[0], pose_fn=_targets(buffer).reference_pose,
        origin_fn=lambda: _targets(buffer).reference_pose('base_footprint'), **options)


def test_replay_stays_in_the_room_while_the_base_moves():
    buffer, clock = _Buffer(_base(1.0, 0.0, 0.0)), [100.0]
    policy, state = _replay(buffer, clock), {**_step([0.3, 0, 0, 0, 0, 0]), 'other': 0.7}
    steps, _, _ = policy.predict({}, state)
    assert len(steps) == 5
    assert steps[0]['ee.right.x'] == pytest.approx(0.45)
    assert steps[0]['finger'] == pytest.approx(0.05)
    assert steps[0]['other'] == 0.7
    clock[0], buffer.T = 101.0, _base(1.5, 0.2, 0.3)
    step = policy.predict({}, state)[0][0]
    there = _targets(buffer).to_odom(step)
    assert [there[f'ee.right.{a}'] for a in 'xyz'] == pytest.approx([1.95, 0.0, 0.5])
    clock[0] = 200.0  # after the end it holds the last pose
    last = _targets(buffer).to_odom(policy.predict({}, state)[0][-1])
    assert last['ee.right.x'] == pytest.approx(2.4)


def test_replay_places_the_demo_by_its_own_frame():
    """Demo poses in base_footprint, the robot's in body_lift_link 0.5 m above it."""
    buffer = _Buffer(_base(1.0, 0.0, 0.0), lift=0.5)
    policy = _replay(buffer, [0.0], approach_s=2.0)
    step = policy.predict({}, _step([0.3, 0, 0.1, 0, 0, 0]))[0][0]
    assert [step[f'ee.right.{a}'] for a in 'xyz'] == pytest.approx([0.3, 0.0, 0.1], abs=2e-3)
    policy = _replay(buffer, [0.0])
    step = policy.predict({}, _step([0.3, 0, 0.1, 0, 0, 0]))[0][0]
    assert [step[f'ee.right.{a}'] for a in 'xyz'] == pytest.approx([0.45, 0.0, -0.5])


def test_replay_speed_and_approach():
    clock = [0.0]
    policy = _replay(_Buffer(_base(0, 0, 0)), clock, speed=0.5, approach_s=2.0)
    state = _step([0.3, 0, 0, 0, 0, 0])
    first = policy.predict({}, state)[0][0]
    assert 0.3 < first['ee.right.x'] < 0.31  # starts where the hand is
    clock[0] = 3.9  # 2 s into the path at half speed = 1 s of the demo
    assert policy.predict({}, state)[0][0]['ee.right.x'] == pytest.approx(0.9)


def test_replay_refuses_a_dataset_without_hand_poses():
    with pytest.raises(ValueError):
        ReplayPolicy({'finger': np.zeros(3)}, 10.0, ['ee.right.x'], 5, 10.0, 'rotvec',
                     now_fn=lambda: 0.0, pose_fn=lambda: np.eye(4),
                     origin_fn=lambda: np.eye(4))


def test_pose_values_inverts_pose_matrix():
    values = [0.1, 0.2, 0.3, 0.5, -1.2, 2.0]
    assert pose_values(pose_matrix(values, 'rotvec'), 'rotvec') == pytest.approx(values)


def test_launch_arguments_of_the_controller(tmp_path):
    config = tmp_path / 'deploy.yaml'
    config.write_text('/**: {ros__parameters: {ee_servo: {tracker: wbc}, robot: {descriptor_id: '
                      'sobit_home, descriptor_args: [hand_left_type=yubi, yubi_model=official]}}}')
    assert wbc_launch_arguments(str(config)) == {
        'robot': 'sobit_home', 'mode': 'whole_body',
        'xacro_args': 'hand_left_type:=yubi yubi_model:=official'}
    config.write_text('/**: {ros__parameters: {ee_servo: {max_lag_m: 0.1}}}')
    assert wbc_launch_arguments(str(config)) == {}


def test_replay_approach_is_defined_at_every_time():
    """Rounding must not leave the range of the interpolation near its end."""
    clock = [0.0]
    policy = _replay(_Buffer(_base(0, 0, 0)), clock, approach_s=5.0)
    state = _step([0.3, 0, 0, 0, 0, 0.5])
    xs = []
    for clock[0] in np.arange(0.0, 5.5, 0.0037):
        xs.append(policy.predict({}, state)[0][0]['ee.right.x'])
    assert np.abs(np.diff(xs)).max() < 0.01
