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


"""
Dream-1 backend for the deploy node: dream.DreamClient behind the fake-policy seam.

An embodiment adapter packs the state and unpacks the reply: JointEmbodiment (route A, the
client's IK, one arm) here, PoseEmbodiment (route B, own IK, both arms) in dream_pose.
No torch, no rclpy; `dream` is imported only in connect(), so tests inject a stand-in client.
"""

from __future__ import annotations

import base64
from dataclasses import dataclass, field
from functools import lru_cache
from threading import Lock
import time
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np
from sobits_vla_common.robot_descriptor import ee_rotation_from_names
from sobits_vla_deploy.fake_policy import FakeBundle

FRAME_SIZE = (320, 176)  # width x height the model sees
JPEG_QUALITY = 85
CAMERA_ROLES = ('overhead', 'wrist_l', 'wrist_r')
OTHER_EMBODIMENT = 'other_embodiment'
# A refused call sleeps at most this long per predict(): stop() must not wait out a 30 s
# pool_warming retry.
MAX_RETRY_SLEEP_S = 5.0
MAX_MODEL_ERRORS_IN_A_ROW = 3
# One call may wait this long: the first answer of a cold model took 3-52 s (2026-10-28);
# the client's 15 s default made it a DreamTimeout retried every second.
TIMEOUT_MS = 45000
# Seconds of ticks before an episode's first call: 9 frames at 5 Hz span 1.6 s, plus one
# tick of slack. The YAM demo fills the window before asking; a 1-frame window decides 2.4 s.
WINDOW_FILL_S = 1.8


@dataclass
class DreamConfig:
    """What model.dream.* (ik client) resolves to: the arm is the model's right, left parked."""

    checkpoint: str
    arm_file: str
    arm_features: List[str]
    hand_features: List[str]
    hand_open: List[float]
    hand_closed: List[float]
    scene_camera: str
    wrist_camera: str = ''
    parked_joints: List[float] = field(default_factory=list)
    row_hz: float = 20.0
    execution_horizon: int = 30

    def __post_init__(self) -> None:
        n_hand = len(self.hand_features)
        for name, values in (('hand_open', self.hand_open), ('hand_closed', self.hand_closed)):
            if len(values) != n_hand:
                raise ValueError(
                    f'model.dream.{name} has {len(values)} values for {n_hand} hand joints '
                    f'{self.hand_features}')
        if not self.parked_joints:
            self.parked_joints = [0.0] * len(self.arm_features)
        if len(self.parked_joints) != len(self.arm_features):
            raise ValueError(
                f'model.dream.parked_joints has {len(self.parked_joints)} values for '
                f'{len(self.arm_features)} arm joints {self.arm_features}')


def embodiment_config(n_joints: int) -> Dict[str, Any]:
    """Build the docs' "On another arm" embodiment: joints, grip and the hand pose per side."""
    state: Dict[str, List[int]] = {}
    for side in ('right', 'left'):
        for part, width in (('arm', n_joints), ('grip', 1), ('eef_xyz', 3), ('eef_rot6', 6)):
            start = sum(end - begin for begin, end in state.values())
            state[f'{side}_{part}'] = [start, start + width]
    return {
        'state': state,
        'action': dict(state),
        'video': {role: f'observation.images.{role}' for role in CAMERA_ROLES},
    }


def policy_config(cfg: DreamConfig) -> Dict[str, Any]:
    """Build the DreamClient.policy() config: route A, the client solves hand poses to joints."""
    return {
        'checkpoint': cfg.checkpoint,
        'embodiment': embodiment_config(len(cfg.arm_features)),
        'ik': {'arm': cfg.arm_file, 'head': 'eef'},
        'timeout_ms': TIMEOUT_MS,
        'action_hz': cfg.row_hz,
        'execution_horizon': cfg.execution_horizon,
    }


def encode_frame(rgb: np.ndarray) -> str:
    """Encode one frame as the model takes it: 16:9 center crop, 320x176, JPEG 85, base64."""
    height, width = rgb.shape[:2]
    target_h = width * 9 // 16
    if height > target_h:
        top = (height - target_h) // 2
        rgb = rgb[top:top + target_h]
    small = cv2.resize(rgb, FRAME_SIZE, interpolation=cv2.INTER_AREA)
    # ObsBuilder images are RGB; imencode expects BGR, else the model sees red and blue swapped
    bgr = cv2.cvtColor(small, cv2.COLOR_RGB2BGR) if small.ndim == 3 else small
    ok, jpeg = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
    if not ok:
        raise RuntimeError('JPEG encoding failed')
    return base64.b64encode(jpeg.tobytes()).decode('ascii')


@lru_cache(maxsize=1)
def black_frame() -> str:
    """Encode the frame sent for a camera the robot lacks (never another camera's view)."""
    return encode_frame(np.zeros((FRAME_SIZE[1], FRAME_SIZE[0], 3), np.uint8))


def grip_from_joints(joints: Any, closed: Any, open_: Any) -> float:
    """0 closed .. 1 open: the measured hand projected onto the closed->open segment."""
    q, c, o = (np.asarray(v, dtype=float) for v in (joints, closed, open_))
    axis = o - c
    norm = float(axis @ axis)
    if norm <= 0.0:
        return 1.0
    return float(np.clip((q - c) @ axis / norm, 0.0, 1.0))


def joints_from_grip(grip: float, closed: Any, open_: Any) -> List[float]:
    """Hand joint targets for a grip in 0..1, linear between the closed and open poses."""
    g = float(np.clip(grip, 0.0, 1.0))
    return [float(c + g * (o - c)) for c, o in zip(closed, open_)]


def retry_after_s(error: BaseException) -> Optional[float]:
    """
    Return seconds before the same call may succeed, None when it never will.

    Duck-typed on the error's class name and attributes, so no dream import is needed.
    """
    name = type(error).__name__
    if name == 'DreamSessionExpired':
        return 0.0
    if name in ('DreamTimeout', 'DreamProtocolError'):
        return 1.0
    if getattr(error, 'retryable', False):
        return float(getattr(error, 'retry_after_s', None) or 1.0)
    return None


class JointEmbodiment:
    """Route A adapter: joints and grip out, q_r_chunk (the client's IK) back in."""

    def __init__(self, cfg: DreamConfig) -> None:
        self.cfg = cfg
        self.n_joints = len(cfg.arm_features)

    @property
    def cameras(self) -> Dict[str, str]:
        return {'overhead': self.cfg.scene_camera, 'wrist_r': self.cfg.wrist_camera, 'wrist_l': ''}

    @property
    def driven_features(self) -> List[str]:
        return list(self.cfg.arm_features) + list(self.cfg.hand_features)

    def policy_config(self) -> Dict[str, Any]:
        return policy_config(self.cfg)

    def ready(self) -> bool:
        return True

    def ensure_frames(self, lookup: Any) -> bool:
        return True

    def state(self, state_vector: Dict[str, float]) -> Optional[Dict[str, np.ndarray]]:
        cfg = self.cfg
        right = [float(state_vector.get(f, 0.0)) for f in cfg.arm_features]
        hand = [float(state_vector.get(f, 0.0)) for f in cfg.hand_features]
        return {
            'state.right_arm': np.asarray(right, dtype=np.float32),
            'state.right_grip': np.asarray(
                [grip_from_joints(hand, cfg.hand_closed, cfg.hand_open)], dtype=np.float32),
            'state.left_arm': np.asarray(cfg.parked_joints, dtype=np.float32),
            'state.left_grip': np.asarray([1.0], dtype=np.float32),
        }

    def steps(
        self, action: Dict[str, Any], state_vector: Dict[str, float],
    ) -> List[Dict[str, float]]:
        """Map q_r_chunk rows (joints, grip) to the driven keys per row."""
        rows = np.asarray(action['q_r_chunk'], dtype=float)
        n = self.n_joints
        if rows.ndim != 2 or rows.shape[1] < n + 1:
            raise RuntimeError(f'q_r_chunk has shape {rows.shape}, expected (rows, {n + 1})')
        out = []
        for row in rows:
            step = dict(zip(self.cfg.arm_features, (float(v) for v in row[:n])))
            step.update(zip(self.cfg.hand_features,
                            joints_from_grip(row[n], self.cfg.hand_closed, self.cfg.hand_open)))
            out.append(step)
        return out


class DreamPolicy:
    """Feed DreamClient every camera tick (observe); turn its replies into steps (predict)."""

    def __init__(self, embodiment: Any, action_keys: List[str], actions_per_chunk: int,
                 client: Any = None, logger: Any = None, now_fn: Any = None) -> None:
        if isinstance(embodiment, DreamConfig):
            embodiment = JointEmbodiment(embodiment)
        self.embodiment = embodiment
        self.action_keys = list(action_keys)
        self.actions_per_chunk = max(int(actions_per_chunk), 1)
        self.client = client
        self.logger = logger
        # Clock the rows play on (the node's sim clock): the smoother's round trip in rows.
        self._now = now_fn or time.monotonic
        self.prompt = ''
        driven = set(embodiment.driven_features)
        self.hold_features = [key for key in self.action_keys if key not in driven]
        self._needs_reset = True
        self._closed = False
        self._fatal: Optional[BaseException] = None
        self._errors_in_a_row = 0
        self._obs_lock = Lock()
        self._call_lock = Lock()
        # (frames, observation, capture time) of the newest tick; the time is the camera
        # stamp when given, else monotonic at the call, as the client times ticks itself.
        self._last_obs: Optional[Tuple[Dict[str, str], Dict[str, Any], float]] = None
        self._last_images: Dict[str, Any] = {}
        self._episode_t0: Optional[float] = None
        self._window_filled = False

    @property
    def cfg(self) -> Any:
        return getattr(self.embodiment, 'cfg', None)

    def connect(self) -> None:
        """Open the client (key from ~/.dreamlabs/credentials) and pick the model."""
        if self.client is None:
            import dream

            self.client = dream.DreamClient()
        self.client.policy(self.embodiment.policy_config())

    def close(self) -> None:
        self._closed = True
        if self.client is not None and hasattr(self.client, 'close'):
            self.client.close()

    def update_task_label(self, label: str) -> None:
        # A new prompt alone keeps the model's memory of the episode: start a new one.
        self.prompt = label
        self._needs_reset = True

    def reset(self) -> None:
        self._needs_reset = True

    @property
    def last_timing(self) -> Any:
        return getattr(self.client, 'last_timing', None)

    def observation(
        self, images: Dict[str, Any], state: Dict[str, float],
    ) -> Optional[Tuple[dict, dict]]:
        """Pack the frames and state the client takes; None until the scene camera sends."""
        cameras = self.embodiment.cameras
        scene = images.get(cameras['overhead'])
        if scene is None:
            return None
        parts = self.embodiment.state(state)
        if parts is None:
            return None
        frames = {'video.overhead': encode_frame(scene)}
        for role in ('wrist_r', 'wrist_l'):
            frame = images.get(cameras[role]) if cameras[role] else None
            frames[f'video.{role}'] = encode_frame(frame) if frame is not None else black_frame()
        return frames, {'prompt': self.prompt, **parts}

    def observe(self, images: Dict[str, Any], state: Dict[str, float],
                stamps: Optional[Dict[str, float]] = None) -> bool:
        """
        Hand the client one camera tick; False when no camera had a new frame (never stale).

        `stamps` holds each camera's capture time in seconds; the scene camera's times the
        tick (sim time under use_sim_time), so the 0.2 s window follows the cameras' clock.
        """
        cams = [c for c in self.embodiment.cameras.values() if c]
        fresh = any(
            images.get(c) is not None and images.get(c) is not self._last_images.get(c)
            for c in cams)
        if not fresh or self._closed:
            return False
        packed = self.observation(images, state)
        if packed is None:
            return False
        self._last_images = {c: images.get(c) for c in cams}
        stamp = (stamps or {}).get(self.embodiment.cameras['overhead'])
        when = float(stamp) if stamp else time.monotonic()
        with self._obs_lock:
            self._last_obs = (*packed, when)
            # Across a reset the frames belong to the old episode: predict() opens the new one
            # with this tick.
            if self._needs_reset or self._fatal is not None:
                return False
            self.client.set_observation(*packed, timestamp=when)
            self._window_filled = (
                self._window_filled or when - (self._episode_t0 or when) >= WINDOW_FILL_S)
        return True

    def predict(
        self, obs_frame: Dict[str, Any], state_vector: Dict[str, float],
    ) -> Tuple[List[Dict[str, float]], None, int]:
        """Return (steps, None, 0) like FakePolicy.predict; no steps while the model is silent."""
        if self._fatal is not None:
            raise self._fatal
        with self._call_lock:
            if self._needs_reset and not self._begin_episode():
                time.sleep(0.1)
                return [], None, 0
            if not self._window_filled:
                # Keep ticking until the client holds a full window; act on nothing meanwhile.
                time.sleep(0.1)
                return [], None, 0
            with self._obs_lock:
                sent = self._last_obs[1] if self._last_obs is not None else None
            t0 = self._now()
            try:
                action = self.client.get_action()
            except Exception as error:  # every dream error is classified by retry_after_s()
                self._on_error(error)
                return [], None, 0
            if sent is not None and hasattr(self.embodiment, 'smooth'):
                action = self.embodiment.smooth(action, sent, self._now() - t0)
        self._errors_in_a_row = 0
        return self.chunk_to_steps(action, state_vector), None, 0

    def refill_due(self, executed: int, remaining: int) -> bool:
        """Client pacing: ask early while calls stay under sync_above_ms, else after the chunk."""
        due = getattr(self.client, 'refill_due', None)
        return remaining == 0 if due is None else bool(due(executed, remaining))

    def chunk_to_steps(
        self, action: Dict[str, Any], state_vector: Dict[str, float],
    ) -> List[Dict[str, float]]:
        """Rows from the embodiment, cut to the chunk; other keys hold measured, *.vel zero."""
        hold = {
            key: 0.0 if key.endswith('.vel') else float(state_vector.get(key, 0.0))
            for key in self.hold_features
        }
        steps = []
        for row in self.embodiment.steps(action, state_vector)[:self.actions_per_chunk]:
            step = dict(hold)
            step.update(row)
            steps.append(step)
        return steps

    def _begin_episode(self) -> bool:
        """Start the episode: reset_episode() then the newest tick; False when no tick came yet."""
        with self._obs_lock:
            if self._last_obs is None:
                return False
            frames, observation, when = self._last_obs
            self.client.reset_episode()
            if hasattr(self.embodiment, 'reset'):
                self.embodiment.reset()
            self.client.set_observation(frames, observation, timestamp=when)
            self._needs_reset = False
            self._episode_t0 = when
            self._window_filled = WINDOW_FILL_S <= 0.0
        return True

    def _on_error(self, error: BaseException) -> None:
        wait = retry_after_s(error)
        if wait is None:
            self._fatal = error
            raise error
        reason = getattr(error, 'reason', None)
        self._errors_in_a_row = self._errors_in_a_row + 1 if reason == 'error' else 0
        if self._errors_in_a_row > MAX_MODEL_ERRORS_IN_A_ROW:
            self._fatal = error
            raise error
        self._log('Dream-1 call refused ({}: {}); asking again in {:.1f} s'.format(
            type(error).__name__, reason or error, wait))
        self._sleep(wait)

    def _sleep(self, seconds: float) -> None:
        deadline = time.monotonic() + min(seconds, MAX_RETRY_SLEEP_S)
        while not self._closed and time.monotonic() < deadline:
            time.sleep(0.2)

    def _log(self, msg: str) -> None:
        if self.logger is not None:
            self.logger.warning(msg)
        else:
            print(f'[WARN] {msg}')


def dream_bundle(embodiment: Any, action_keys: List[str], actions_per_chunk: int,
                 client: Any = None, logger: Any = None, now_fn: Any = None) -> FakeBundle:
    """
    Build the bundle the node applies in place of PolicyLoader.load_policy().

    The node calls .policy.connect() once wired.
    """
    return FakeBundle(
        policy=DreamPolicy(
            embodiment, action_keys, actions_per_chunk, client=client, logger=logger,
            now_fn=now_fn),
        rtc_enabled=False,
        model_action_feature_names=list(action_keys),
        model_use_relative_actions=False,
        model_ee_relative=False,
        model_ee_rotation=ee_rotation_from_names(list(action_keys)),
        expected_state_dim=None,
        preprocessor=None,
        postprocessor=None,
    )
