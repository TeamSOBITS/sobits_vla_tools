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
"""Targets in the odometry frame (ee_servo.tracker: wbc)."""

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
