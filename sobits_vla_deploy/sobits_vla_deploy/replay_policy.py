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
"""Replays a dataset episode as the policy (`model.replay.*`), to test the path behind it."""

import glob
import json
import os
import time
from typing import Any, Callable, Dict, List, Optional, Tuple

import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from sobits_vla_common.robot_descriptor import EE_ROTATION_AXES
from sobits_vla_deploy.fake_policy import FakeBundle
from sobits_vla_deploy.odom_targets import pose_matrix, pose_values


def load_episode(dataset: str, episode: int) -> Tuple[Dict[str, np.ndarray], float, str]:
    """Return ({action name: values}, fps, frame of its ee poses) of a local LeRobot v3 dataset."""
    import pyarrow.parquet as pq

    dataset = os.path.expanduser(dataset)
    with open(os.path.join(dataset, 'meta', 'info.json')) as f:
        info = json.load(f)
    with open(os.path.join(dataset, 'meta', 'sobits_vla_info.json')) as f:
        ee_frames = json.load(f)['action_convention']['ee_frames']
    frames = {ee['target'] for ee in ee_frames.values()}
    if len(frames) != 1:
        raise ValueError(f'{dataset}: its ee poses need one reference frame, got {frames}')
    files = sorted(glob.glob(os.path.join(dataset, 'data', '*', '*.parquet')))
    table = pq.read_table(
        files, columns=['action'], filters=[('episode_index', '=', int(episode))])
    if table.num_rows == 0:
        raise ValueError(f'{dataset} has no episode {episode}')
    rows = np.asarray(table['action'].to_pylist(), dtype=float)
    names = info['features']['action']['names']
    return {name: rows[:, i] for i, name in enumerate(names)}, float(info['fps']), frames.pop()


class ReplayPolicy:
    """
    A perfect policy: at every call it returns what the demo does from this moment on.

    The demo is placed in the room once: its frame (origin_fn) on the robot's at the first call.
    The rows are relative to the reference frame (pose_fn) of now, like those of a real policy.
    """

    def __init__(self, columns: Dict[str, np.ndarray], fps: float, action_keys: List[str],
                 actions_per_chunk: int, control_hz: float, rotation: str,
                 now_fn: Callable[[], float], pose_fn: Callable[[], Optional[np.ndarray]],
                 origin_fn: Callable[[], Optional[np.ndarray]],
                 speed: float = 1.0, approach_s: float = 4.0, latency_s: float = 0.15,
                 logger: Any = None):
        self.action_keys = list(action_keys)
        self.rows = int(actions_per_chunk)
        self.control_hz = control_hz
        self.rotation = rotation
        self.now_fn = now_fn
        self.pose_fn = pose_fn
        self.origin_fn = origin_fn
        self.speed = speed
        self.approach_s = approach_s
        self.latency_s = latency_s
        self.logger = logger
        n = len(next(iter(columns.values())))
        self.times = np.arange(n) / fps / speed
        self.columns = columns
        self.poses = {}
        for arm in sorted({k.split('.')[1] for k in self.action_keys if k.startswith('ee.')}):
            keys = [f'ee.{arm}.{ax}' for ax in EE_ROTATION_AXES[rotation]]
            if any(k not in columns for k in keys):
                raise ValueError(f'The replayed dataset has no {keys}')
            angles = np.stack([columns[k] for k in keys[3:]], axis=1)
            turn = (Rotation.from_rotvec(angles) if rotation == 'rotvec'
                    else Rotation.from_euler('xyz', angles))
            self.poses[arm] = (
                keys, np.stack([columns[k] for k in keys[:3]], axis=1), Slerp(self.times, turn))
        self.reset()

    def reset(self) -> None:
        """Start over with the next call (a new episode)."""
        self.start: Optional[float] = None
        self.origin: Optional[np.ndarray] = None
        self.first: Dict[str, np.ndarray] = {}

    def _pose(self, arm: str, t: float) -> np.ndarray:
        """Demo pose at t; before 0 a smooth way there from the measured pose."""
        _, xyz, turn = self.poses[arm]
        s = float(np.clip(t, 0.0, self.times[-1]))
        T = np.eye(4)
        T[:3, 3] = [np.interp(s, self.times, xyz[:, i]) for i in range(3)]
        T[:3, :3] = turn(s).as_matrix()
        if t >= 0.0 or self.approach_s <= 0.0:
            return T
        u = float(np.clip(1.0 + t / self.approach_s, 0.0, 1.0))
        u = float(np.clip(u ** 3 * (10.0 - 15.0 * u + 6.0 * u * u), 0.0, 1.0))
        first = self.first[arm]
        T[:3, 3] = (1.0 - u) * first[:3, 3] + u * T[:3, 3]
        pair = Rotation.from_matrix(np.stack([first[:3, :3], T[:3, :3]]))
        T[:3, :3] = Slerp([0.0, 1.0], pair)(u).as_matrix()
        return T

    def predict(self, obs_frame: Dict[str, Any], state_vector: Dict[str, float]):
        """Return (steps, raw_model_chunk, used_delay) like InferenceEngine._predict_actions."""
        now, reference = self.now_fn(), self.pose_fn()
        if reference is None:
            return [], None, 0
        if self.start is None:
            origin = self.origin_fn()
            if origin is None:
                return [], None, 0
            self.start, self.origin = now + self.approach_s, origin
            to_demo = np.linalg.inv(origin) @ reference
            self.first = {
                arm: to_demo @ pose_matrix([float(state_vector[k]) for k in keys], self.rotation)
                for arm, (keys, _, _) in self.poses.items()}
            if self.logger is not None:
                self.logger.info(f'replay: demo starts at {self.start:.3f} s, origin '
                                 f'{[round(float(v), 5) for v in origin[:3, :].ravel()]}')
        to_now = np.linalg.inv(reference) @ self.origin
        steps = []
        for k in range(self.rows):
            t = now - self.start + (k + 1) / self.control_hz
            step = {}
            for key in self.action_keys:
                if key in self.columns and not key.startswith('ee.'):
                    step[key] = float(np.interp(t, self.times, self.columns[key]))
                elif not key.startswith('ee.'):
                    step[key] = 0.0 if key.endswith('.vel') else float(state_vector.get(key, 0.0))
            for arm, (keys, _, _) in self.poses.items():
                step.update(zip(keys, pose_values(to_now @ self._pose(arm, t), self.rotation)))
            steps.append(step)
        time.sleep(self.latency_s)
        return steps, None, 0


def replay_bundle(policy: ReplayPolicy) -> FakeBundle:
    """Build the bundle the node applies in place of PolicyLoader.load_policy()."""
    return FakeBundle(
        policy=policy, rtc_enabled=False, model_action_feature_names=list(policy.action_keys),
        model_use_relative_actions=False, model_ee_relative=False,
        model_ee_rotation=policy.rotation, expected_state_dim=None,
        preprocessor=None, postprocessor=None)
