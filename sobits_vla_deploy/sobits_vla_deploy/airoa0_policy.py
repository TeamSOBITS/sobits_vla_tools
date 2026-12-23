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
AIRoA-0 (A-0) backend for the deploy node: an HTTP policy server behind the fake-policy seam.

The model runs in its own Python 3.11 venv (JAX); this client only packs the observation
and unpacks the reply, following AIRoA's robot runner (airoa-org/openarm-pipeline,
doc/policy.md). State (11): right gripper tip in the left tip's frame (xyz, 6D rotation)
and both finger openings. Action rows (20): each tip's target relative to its pose at the
observation, then both openings. No torch, no rclpy.

Layout 'yubi16' is AIRoA's plain pi0.5 YUBI policies (airoa-org/yubi-real2sim): state (9) =
right hand in the left hand's frame (xyz, quaternion xyzw) and both openings; rows (16) =
each hand's step from its previous row in its own frame (xyz, quaternion), then both openings.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import io
import json
import math
import os
import time
from typing import Any, Callable, Dict, List, Optional, Tuple
import urllib.error
import urllib.request

import numpy as np
from scipy.spatial.transform import Rotation
from sobits_vla_common.robot_descriptor import ee_rotation_from_names
from sobits_vla_deploy.fake_policy import FakeBundle

SIDES = ('left', 'right')
VIEWS = {'left': 'left_wrist_0_rgb', 'right': 'right_wrist_0_rgb'}
EE_AXES = ('x', 'y', 'z', 'rx', 'ry', 'rz')
STATE_DIM, ACTION_DIM = 11, 20
# layout -> (state dim, action dim, values per hand in a row)
# Pad tips ahead of hand_*_end_effector_link on its x [m] (YUBI pads end 0.089 from hand_root).
PAD_TIP_X = 0.035
LAYOUTS = {'a0': (STATE_DIM, ACTION_DIM, 9), 'yubi16': (9, 16, 7)}


def transform(xyz: Any, rotation: np.ndarray) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = rotation
    t[:3, 3] = np.asarray(xyz, dtype=float)
    return t


def transform_from_pose(pose: Any) -> np.ndarray:
    """[x, y, z, rx, ry, rz] (rotation vector) -> 4x4."""
    pose = np.asarray(pose, dtype=float)
    return transform(pose[:3], Rotation.from_rotvec(pose[3:6]).as_matrix())


def pose_from_transform(t: np.ndarray) -> List[float]:
    return [*(float(v) for v in t[:3, 3]),
            *(float(v) for v in Rotation.from_matrix(t[:3, :3]).as_rotvec())]


def invert(t: np.ndarray) -> np.ndarray:
    out = np.eye(4)
    out[:3, :3] = t[:3, :3].T
    out[:3, 3] = -t[:3, :3].T @ t[:3, 3]
    return out


def pose9(t: np.ndarray) -> np.ndarray:
    """Pack xyz and the 6D rotation: the rotation matrix's first two columns."""
    return np.concatenate([t[:3, 3], t[:3, 0], t[:3, 1]])


def from_pose9(v: Any) -> np.ndarray:
    """Unpack pose9 to 4x4, the two columns made orthonormal (Gram-Schmidt)."""
    v = np.asarray(v, dtype=float)
    a = v[3:6] / np.linalg.norm(v[3:6])
    b = v[6:9] - (a @ v[6:9]) * a
    b = b / np.linalg.norm(b)
    return transform(v[:3], np.column_stack([a, b, np.cross(a, b)]))


def pose7(t: np.ndarray) -> np.ndarray:
    """Pack xyz and the quaternion xyzw, w >= 0 (the hemisphere of the yubi16 norm stats)."""
    q = Rotation.from_matrix(t[:3, :3]).as_quat()
    return np.concatenate([t[:3, 3], -q if q[3] < 0.0 else q])


def from_pose7(v: Any) -> np.ndarray:
    v = np.asarray(v, dtype=float)
    return transform(v[:3], Rotation.from_quat(v[3:7] / np.linalg.norm(v[3:7])).as_matrix())


def step_size(a: np.ndarray, b: np.ndarray) -> Tuple[float, float]:
    """From a to b: metres, radians."""
    d = invert(a) @ b
    return float(np.linalg.norm(d[:3, 3])), float(
        np.linalg.norm(Rotation.from_matrix(d[:3, :3]).as_rotvec()))


@dataclass
class Airoa0Side:
    """One gripper: its descriptor ee pose, finger joint feature and wrist camera."""

    ee: str
    finger: str
    camera: str
    drive: bool = True

    def ee_keys(self) -> List[str]:
        return [f'ee.{self.ee}.{ax}' for ax in EE_AXES]


@dataclass
class Airoa0Config:
    """What model.airoa0.* resolves to."""

    sides: Dict[str, Airoa0Side]
    server_url: str = 'http://127.0.0.1:8000'
    # A-0 tip in the descriptor ee_link frame: the tip is 0.088 m along hand_root's x and
    # hand_*_end_effector_link sits at 0.055 m.
    tcp_offset_m: List[float] = field(default_factory=lambda: [0.033, 0.0, 0.0])
    # Rows of a reply to play; 0 plays all of them.
    execute_rows: int = 0
    # A row's finger opening goes out this many rows early, as AIRoA's runner sends it.
    finger_lead_rows: int = 1
    opening_range: List[float] = field(default_factory=lambda: [0.0, 0.7854])
    # 'commanded' anchors a chunk on the last row sent (AIRoA's runner), 'measured' on TF.
    anchor: str = 'commanded'
    # A commanded anchor further than this from the measured tip is dropped for the measured one.
    max_anchor_lag_m: float = 0.05
    max_anchor_lag_rad: float = 0.35
    # Step limits of AIRoA's runner: first row from the anchor, then row to row.
    max_step_m: float = 0.04
    max_step_rad: float = math.radians(10.0)
    max_row_step_m: float = 0.10
    max_row_step_rad: float = math.radians(30.0)
    timeout_s: float = 30.0
    session: str = 'sobits_vla_deploy'
    seed: int = 0
    # 'a0': tip-relative pose9 rows (AIRoA-0); 'yubi16': row-to-row pose7 steps (yubi-real2sim).
    layout: str = 'a0'
    # Lowest z [m, reference frame] of the ee link and pad tips; rows below are raised to it.
    # Stands in for a fixed base: a free base is levered over when the arm presses the floor.
    floor_z_m: float = -math.inf
    # Joint angle = policy opening + this [rad]. yubi-real2sim turns its fingers by -0.102 rad
    # (gripper_calib_rad.json), so its policies' 0.37 rad on a cup is 0.27 rad of the CAD joint.
    finger_offset_rad: float = 0.0
    # Sync clients ask for the next chunk when the last row is popped, one row early: a copy of
    # the last row delays the request until that row has run (and holds while the server answers).
    hold_last_row: bool = False
    # The interpolator runs the first row after a reset in one tick: a leading row at the measured
    # tip takes that tick, so row 1 gets the full interpolation.
    seed_first_row: bool = False

    def __post_init__(self) -> None:
        if set(self.sides) != set(SIDES):
            raise ValueError(f'model.airoa0 needs both sides {SIDES}, got {sorted(self.sides)}')
        if self.anchor not in ('commanded', 'measured'):
            raise ValueError(f'model.airoa0.anchor must be commanded or measured: {self.anchor!r}')
        if self.layout not in LAYOUTS:
            raise ValueError(
                f'model.airoa0.layout must be one of {sorted(LAYOUTS)}: {self.layout!r}')
        if len(self.tcp_offset_m) != 3 or len(self.opening_range) != 2:
            raise ValueError('model.airoa0.tcp_offset_m takes 3 values, opening_range 2')


class HttpClient:
    """The policy server's three calls; tests inject a stand-in with the same methods."""

    def __init__(self, url: str, timeout_s: float) -> None:
        self.url = url.rstrip('/')
        self.timeout_s = timeout_s

    def metadata(self) -> Dict[str, Any]:
        with urllib.request.urlopen(self.url + '/metadata', timeout=self.timeout_s) as reply:
            return json.load(reply)

    def infer(self, arrays: Dict[str, Any]) -> Dict[str, Any]:
        buf = io.BytesIO()
        np.savez(buf, **arrays)
        try:
            with urllib.request.urlopen(
                    self.url + '/infer', buf.getvalue(), timeout=self.timeout_s) as reply:
                return json.load(reply)
        except urllib.error.HTTPError as error:
            raise RuntimeError('AIRoA-0 server refused the request: {}'.format(
                error.read().decode('utf-8', 'replace')[:300])) from error


class Airoa0Policy:
    """Ask the server once per chunk (predict) and turn its rows into ee.* and finger steps."""

    def __init__(self, cfg: Airoa0Config, action_keys: List[str], actions_per_chunk: int,
                 client: Any = None, logger: Any = None,
                 now_fn: Optional[Callable[[], float]] = None) -> None:
        self.cfg = cfg
        self.action_keys = list(action_keys)
        self.actions_per_chunk = max(int(actions_per_chunk), 1)
        self.client = client
        self.logger = logger
        self._now = now_fn or time.monotonic
        self.prompt = ''
        self.state_dim, self.action_dim, self._hand_dim = LAYOUTS[cfg.layout]
        self._tip = transform(cfg.tcp_offset_m, np.eye(3))
        self._tip_inv = invert(self._tip)
        driven = [k for s in SIDES for k in cfg.sides[s].ee_keys()]
        driven += [cfg.sides[s].finger for s in SIDES]
        missing = [k for k in driven if k not in self.action_keys]
        if missing:
            raise ValueError(f'model.airoa0 drives {missing}, not among the action keys')
        self.hold_features = [k for k in self.action_keys if k not in set(driven)]
        self._needs_reset = True
        self._first_chunk = True
        self._requests = 0
        # Last ee target sent per side (4x4, reference frame): the next chunk's anchor.
        self._last_cmd: Dict[str, np.ndarray] = {}
        self.last_reply: Dict[str, Any] = {}

    def connect(self) -> None:
        """Open the client and check the server speaks this layout's dimensions."""
        if self.client is None:
            self.client = HttpClient(self.cfg.server_url, self.cfg.timeout_s)
        meta = self.client.metadata()
        dims = (int(meta.get('state_dim', 0)), int(meta.get('action_dim', 0)))
        if dims != (self.state_dim, self.action_dim):
            raise RuntimeError(
                f'AIRoA-0 server at {self.cfg.server_url} reports state/action dims {dims}, '
                f'layout {self.cfg.layout!r} speaks {(self.state_dim, self.action_dim)}')
        if self.cfg.hold_last_row or self.cfg.seed_first_row:
            self._log_info('AIRoA-0 rows: hold_last_row={} seed_first_row={}'.format(
                self.cfg.hold_last_row, self.cfg.seed_first_row))
        self._log_info('AIRoA-0 server: {}'.format(
            {k: meta.get(k) for k in ('checkpoint', 'mode', 'task', 'pa_text', 'action_hz',
                                      'chunk_steps')}))

    def close(self) -> None:
        self.client = None

    def update_task_label(self, label: str) -> None:
        self.prompt = label
        self._needs_reset = True
        self._first_chunk = True

    def reset(self) -> None:
        self._needs_reset = True
        self._first_chunk = True
        self._last_cmd = {}

    def _image(self, obs_frame: Dict[str, Any], camera: str) -> Optional[np.ndarray]:
        # ObsBuilder keys are observation.images.<cam> with lerobot importable, else bare names.
        image = obs_frame.get(f'observation.images.{camera}')
        return obs_frame.get(camera) if image is None else image

    def _tips(self, state_vector: Dict[str, float]) -> Optional[Dict[str, np.ndarray]]:
        """Measured tip of each gripper in the reference frame; None until TF has both."""
        tips = {}
        for side in SIDES:
            keys = self.cfg.sides[side].ee_keys()
            if any(k not in state_vector for k in keys):
                return None
            ee = transform_from_pose([float(state_vector[k]) for k in keys])
            tips[side] = ee @ self._tip
        return tips

    def observation(self, obs_frame: Dict[str, Any], state_vector: Dict[str, float],
                    tips: Dict[str, np.ndarray]) -> Optional[Dict[str, Any]]:
        """Pack the request; None while a wrist camera has no frame."""
        fingers = [float(state_vector.get(self.cfg.sides[s].finger, 0.0))
                   - self.cfg.finger_offset_rad
                   for s in SIDES]
        pack = pose9 if self.cfg.layout == 'a0' else pose7
        arrays: Dict[str, Any] = {
            'state': np.concatenate(
                [pack(invert(tips['left']) @ tips['right']), fingers]).astype(np.float32),
            'timestamp': np.float64(self._now()),
            'session': self.cfg.session,
            'reset': bool(self._needs_reset),
            # A new noise sample per request: a fixed one repeats its bias in every chunk.
            'seed': int(self.cfg.seed) + self._requests,
        }
        if self.prompt:
            arrays['prompt'] = self.prompt
        for side in SIDES:
            image = self._image(obs_frame, self.cfg.sides[side].camera)
            if image is None:
                return None
            arrays[VIEWS[side]] = np.ascontiguousarray(image, dtype=np.uint8)
        return arrays

    def _anchor(self, side: str, measured: np.ndarray) -> np.ndarray:
        """Tip the chunk is put on: the last commanded one while the arm tracks it."""
        last = self._last_cmd.get(side)
        if self.cfg.anchor != 'commanded' or last is None:
            return measured
        lin, ang = step_size(measured, last @ self._tip)
        if lin > self.cfg.max_anchor_lag_m or ang > self.cfg.max_anchor_lag_rad:
            return measured
        return last @ self._tip

    def predict(
        self, obs_frame: Dict[str, Any], state_vector: Dict[str, float],
    ) -> Tuple[List[Dict[str, float]], None, int]:
        """Return (steps, None, 0) like FakePolicy.predict; no steps before cameras and TF."""
        tips = self._tips(state_vector)
        arrays = None if tips is None else self.observation(obs_frame, state_vector, tips)
        if arrays is None:
            time.sleep(0.05)
            return [], None, 0
        reply = self.client.infer(arrays)
        self._requests += 1
        self._needs_reset = False
        self.last_reply = {k: reply.get(k) for k in ('latency_s', 'history_slots_used',
                                                     'action_hz', 'stage')}
        actions = np.asarray(reply.get('actions'), dtype=float)
        if actions.ndim != 2 or actions.shape[1] != self.action_dim or not len(actions) \
                or not np.isfinite(actions).all():
            raise RuntimeError(f'not a chunk of {self.action_dim} values per row: {actions.shape}')
        return self.chunk_to_steps(actions, state_vector, tips), None, 0

    def chunk_to_steps(self, actions: np.ndarray, state_vector: Dict[str, float],
                       tips: Dict[str, np.ndarray]) -> List[Dict[str, float]]:
        """Rows -> ee.<name>.* (ee link, reference frame) + finger joints; other keys hold."""
        cfg = self.cfg
        n = len(actions) if cfg.execute_rows <= 0 else min(cfg.execute_rows, len(actions))
        n = min(n, self.actions_per_chunk)
        poses: Dict[str, List[np.ndarray]] = {}
        for index, side in enumerate(SIDES):
            arm = cfg.sides[side]
            anchor = self._anchor(side, tips[side])
            if not arm.drive:
                poses[side] = [anchor @ self._tip_inv] * n
                continue
            rows = [tip @ self._tip_inv
                    for tip in self._row_tips(anchor, actions[:n], index)]
            n = min(n, self._safe_rows(side, anchor @ self._tip_inv, rows))
            poses[side] = [self._above_floor(row) for row in rows]
        hold = {k: 0.0 if k.endswith('.vel') else float(state_vector.get(k, 0.0))
                for k in self.hold_features}
        lo, hi = cfg.opening_range
        steps = []
        for k in range(n):
            step = dict(hold)
            finger_row = actions[min(k + max(cfg.finger_lead_rows, 0), len(actions) - 1)]
            for index, side in enumerate(SIDES):
                arm = cfg.sides[side]
                step.update(zip(arm.ee_keys(), pose_from_transform(poses[side][k])))
                if arm.drive:
                    opening = float(np.clip(finger_row[2 * self._hand_dim + index], lo, hi))
                    step[arm.finger] = max(opening + cfg.finger_offset_rad, 0.0)
                else:
                    step[arm.finger] = float(state_vector.get(arm.finger, 0.0))
            steps.append(step)
        if steps:
            self._last_cmd = {side: poses[side][n - 1] for side in SIDES}
            if cfg.hold_last_row:
                steps.append(dict(steps[-1]))
            if cfg.seed_first_row and self._first_chunk:
                steps.insert(0, self._seed_step(steps[0], state_vector, tips))
        self._first_chunk = False
        return steps

    def _seed_step(self, first: Dict[str, float], state_vector: Dict[str, float],
                   tips: Dict[str, np.ndarray]) -> Dict[str, float]:
        """Return a step at the measured ee poses and fingers, other keys as the first row."""
        step = dict(first)
        for side in SIDES:
            arm = self.cfg.sides[side]
            step.update(zip(arm.ee_keys(), pose_from_transform(tips[side] @ self._tip_inv)))
            step[arm.finger] = float(state_vector.get(arm.finger, first[arm.finger]))
        return step

    def _row_tips(self, anchor: np.ndarray, actions: np.ndarray, index: int) -> List[np.ndarray]:
        """Tip target of each row: a0 rows sit on the anchor, yubi16 rows chain from the last."""
        d = self._hand_dim
        if self.cfg.layout == 'a0':
            return [anchor @ from_pose9(row[d * index:d * index + d]) for row in actions]
        tips, tip = [], anchor
        for row in actions:
            tip = tip @ from_pose7(row[d * index:d * index + d])
            tips.append(tip)
        return tips

    def _above_floor(self, pose: np.ndarray) -> np.ndarray:
        """Raise the ee pose until the ee link and pad tips (PAD_TIP_X ahead) clear floor_z_m."""
        low = min(pose[2, 3], pose[2, 3] + PAD_TIP_X * pose[2, 0])
        if low >= self.cfg.floor_z_m:
            return pose
        out = pose.copy()
        out[2, 3] += self.cfg.floor_z_m - low
        return out

    def _safe_rows(self, side: str, start: np.ndarray, rows: List[np.ndarray]) -> int:
        """Rows before the first one over a step limit (AIRoA's runner refuses the chunk)."""
        cfg = self.cfg
        prev, lin_max, ang_max = start, cfg.max_step_m, cfg.max_step_rad
        for k, row in enumerate(rows):
            lin, ang = step_size(prev, row)
            if not (lin <= lin_max and ang <= ang_max):
                self._log('AIRoA-0 {} row {} moves {:.0f} mm / {:.0f} deg, over the step limit: '
                          'chunk cut to {} rows'.format(
                              side, k, 1000.0 * lin, math.degrees(ang), k))
                return k
            prev, lin_max, ang_max = row, cfg.max_row_step_m, cfg.max_row_step_rad
        return len(rows)

    def _log(self, msg: str) -> None:
        if self.logger is not None:
            self.logger.warning(msg)
        else:
            print(f'[WARN] {msg}')

    def _log_info(self, msg: str) -> None:
        if self.logger is not None:
            self.logger.info(msg)
        else:
            print(f'[INFO] {msg}')


def airoa0_config_from_params(params: Any, group_features: Dict[str, List[str]],
                              cameras: List[str], ee_names: List[str]) -> Airoa0Config:
    """model.airoa0.* -> Airoa0Config, names checked against the active profile."""
    sides = {}
    for side in SIDES:
        p = getattr(params, side)
        features = group_features.get(str(p.hand_group))
        if not features:
            raise RuntimeError('model.airoa0.{}.hand_group {!r} is not an active joint group: {}'
                               .format(side, p.hand_group, sorted(group_features)))
        finger = str(p.finger_joint) or features[0]
        if finger not in features:
            raise RuntimeError('model.airoa0.{}.finger_joint {!r} is not in group {!r}: {}'
                               .format(side, finger, p.hand_group, features))
        if str(p.wrist_camera) not in cameras:
            raise RuntimeError('model.airoa0.{}.wrist_camera {!r} is not an active camera: {}'
                               .format(side, p.wrist_camera, cameras))
        if str(p.ee) not in ee_names:
            raise RuntimeError('model.airoa0.{}.ee {!r} is not a servo-driven ee pose: {}'
                               .format(side, p.ee, ee_names))
        sides[side] = Airoa0Side(ee=str(p.ee), finger=finger, camera=str(p.wrist_camera),
                                 drive=bool(p.drive))
    return Airoa0Config(
        sides=sides,
        server_url=str(params.server_url),
        tcp_offset_m=[float(v) for v in params.tcp_offset_m],
        execute_rows=int(params.execute_rows),
        finger_lead_rows=int(params.finger_lead_rows),
        opening_range=[float(v) for v in params.opening_range],
        anchor=str(params.anchor),
        max_step_m=float(params.max_step_mm) / 1000.0,
        max_step_rad=math.radians(float(params.max_step_deg)),
        max_row_step_m=float(params.max_row_step_mm) / 1000.0,
        max_row_step_rad=math.radians(float(params.max_row_step_deg)),
        timeout_s=float(params.timeout_s),
        seed=int(params.seed),
        layout=str(params.layout),
        floor_z_m=float(params.floor_z_m),
        finger_offset_rad=float(params.finger_offset_rad),
        hold_last_row=_env_flag('SOBITS_AIRoA0_HOLD_LAST_ROW'),
        seed_first_row=_env_flag('SOBITS_AIRoA0_SEED_FIRST_ROW'),
    )


def _env_flag(name: str) -> bool:
    """Opt-in switch from the environment ('1', 'true', 'yes'); off when unset."""
    # Env, not model.airoa0.*: the parameter schema lives in deploy_node.py, not edited here.
    return os.environ.get(name, '').strip().lower() in ('1', 'true', 'yes')


def airoa0_bundle(cfg: Airoa0Config, action_keys: List[str], actions_per_chunk: int,
                  client: Any = None, logger: Any = None, now_fn: Any = None) -> FakeBundle:
    """Build the bundle the node applies in place of PolicyLoader.load_policy()."""
    return FakeBundle(
        policy=Airoa0Policy(cfg, action_keys, actions_per_chunk, client=client, logger=logger,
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
