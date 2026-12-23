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
Dream-1 route B ("your own IK"): the model reads and answers each hand's TCP pose.

Poses come from the ee.<name>.* state (TF, reference frame) and go back as ee.<name>.*
actions for the servo bridge, so both of SOBIT's mirrored arms run. Pure numpy/scipy.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional

import numpy as np
from scipy.spatial.transform import Rotation
from sobits_vla_deploy.dream_policy import (
    CAMERA_ROLES, grip_from_joints, joints_from_grip, OTHER_EMBODIMENT, TIMEOUT_MS,
)

SIDES = ('right', 'left')
# The model's joint slots: sent as zeros, their values may be ignored on another arm.
MODEL_JOINTS = 6
EE_AXES = ('x', 'y', 'z', 'rx', 'ry', 'rz')
STATE_PARTS = (('arm', MODEL_JOINTS), ('gripper', 1), ('grip', 1), ('eef_xyz', 3), ('eef_rot6', 6))
ACTION_PARTS = (('arm', MODEL_JOINTS), ('grip', 1), ('eef_xyz', 3), ('eef_rot6', 6))
TCP_HELP = 'measure it on the real gripper with `dreamcli tcp` (an EE link is not the TCP)'

Lookup = Callable[[str, str], Optional[np.ndarray]]


def tool_rotation(approach: Any, jaw: Any) -> np.ndarray:
    """TCP axes in the EE link frame, as the YAM's: z the fingers point, x they close, y up."""
    z = np.asarray(approach, dtype=float)
    x = np.asarray(jaw, dtype=float)
    if np.linalg.norm(z) < 1e-9 or np.linalg.norm(np.cross(z, x)) < 1e-9:
        raise ValueError(f'approach {list(z)} and jaw {list(x)} must be nonzero and not parallel')
    z = z / np.linalg.norm(z)
    x = x - (x @ z) * z
    x = x / np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def rot6_from_matrix(r: np.ndarray) -> np.ndarray:
    """Encode as the model's rotation_6d: the first two columns (dream_ik mat_to_rot6d)."""
    r = np.asarray(r, dtype=float)
    return np.concatenate([r[:, 0], r[:, 1]])


def matrix_from_rot6(rot6: Any) -> np.ndarray:
    """Gram-Schmidt the two columns back onto SO(3), as dream_ik.decode.rot6d_to_mat."""
    v = np.asarray(rot6, dtype=float)
    b1 = v[:3] / np.linalg.norm(v[:3])
    a2 = v[3:6] - (b1 @ v[3:6]) * b1
    b2 = a2 / np.linalg.norm(a2)
    return np.column_stack([b1, b2, np.cross(b1, b2)])


def transform(xyz: Any, rotation: np.ndarray) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = rotation
    t[:3, 3] = np.asarray(xyz, dtype=float)
    return t


def transform_from_pose(pose: Any) -> np.ndarray:
    """[x, y, z, rx, ry, rz] (rotvec) -> 4x4."""
    pose = np.asarray(pose, dtype=float)
    return transform(pose[:3], Rotation.from_rotvec(pose[3:6]).as_matrix())


def pose_from_transform(t: np.ndarray) -> List[float]:
    """4x4 -> [x, y, z, rx, ry, rz] (rotvec)."""
    rv = Rotation.from_matrix(t[:3, :3]).as_rotvec()
    return [float(v) for v in (*t[:3, 3], *rv)]


def invert(t: np.ndarray) -> np.ndarray:
    out = np.eye(4)
    out[:3, :3] = t[:3, :3].T
    out[:3, 3] = -t[:3, :3].T @ t[:3, 3]
    return out


def embodiment_config() -> Dict[str, Any]:
    """Build the docs' route B embodiment: joint slots, grip (twice), hand pose per side."""

    def parts(spec):
        out: Dict[str, List[int]] = {}
        for side in SIDES:
            for part, width in spec:
                start = sum(end - begin for begin, end in out.values())
                out[f'{side}_{part}'] = [start, start + width]
        return out

    return {
        'state': parts(STATE_PARTS),
        'action': parts(ACTION_PARTS),
        'video': {role: f'observation.images.{role}' for role in CAMERA_ROLES},
    }


@dataclass
class ArmSide:
    """One model side: the SOBIT arm it drives (ee set) or a fixed parked pose (ee empty)."""

    ee: str = ''
    hand_features: List[str] = field(default_factory=list)
    hand_open: List[float] = field(default_factory=list)
    hand_closed: List[float] = field(default_factory=list)
    wrist_camera: str = ''
    base_frame: str = ''
    ee_frame: str = ''
    tcp_xyz: List[float] = field(default_factory=list)
    tcp_approach: List[float] = field(default_factory=list)
    tcp_jaw: List[float] = field(default_factory=list)
    parked_pose: List[float] = field(default_factory=list)

    @property
    def enabled(self) -> bool:
        return bool(self.ee)

    def validate(self, side: str) -> None:
        pre = f'model.dream.{side}'
        if not self.enabled:
            if len(self.parked_pose) != 6:
                raise ValueError(
                    f'{pre}.parked_pose needs [x, y, z, rx, ry, rz] of the parked TCP in the '
                    f'arm base frame when {pre}.ee is empty, got {self.parked_pose}')
            return
        for key in ('base_frame', 'ee_frame'):
            if not getattr(self, key):
                raise ValueError(f'{pre}.{key} is required')
        for key in ('tcp_xyz', 'tcp_approach', 'tcp_jaw'):
            if len(getattr(self, key)) != 3:
                raise ValueError(
                    f'{pre}.{key} must be 3 numbers in the {self.ee_frame!r} frame, got '
                    f'{getattr(self, key)}: {TCP_HELP}')
        tool_rotation(self.tcp_approach, self.tcp_jaw)
        for key in ('hand_open', 'hand_closed'):
            if len(getattr(self, key)) != len(self.hand_features):
                raise ValueError(
                    f'{pre}.{key} has {len(getattr(self, key))} values for '
                    f'{len(self.hand_features)} hand joints {self.hand_features}')

    def tool(self) -> np.ndarray:
        """EE link -> TCP."""
        return transform(self.tcp_xyz, tool_rotation(self.tcp_approach, self.tcp_jaw))

    def ee_keys(self) -> List[str]:
        return [f'ee.{self.ee}.{ax}' for ax in EE_AXES]


class PoseEmbodiment:
    """Route B adapter for DreamPolicy: TCP poses in and out, in each arm's base frame."""

    def __init__(self, sides: Dict[str, ArmSide], scene_camera: str, reference_frame: str,
                 checkpoint: str, row_hz: float = 20.0, execution_horizon: int = 30,
                 smoother: Any = None) -> None:
        if set(sides) != set(SIDES):
            raise ValueError(f'sides must be {SIDES}, got {sorted(sides)}')
        for side, arm in sides.items():
            arm.validate(side)
        if not any(arm.enabled for arm in sides.values()):
            raise ValueError('model.dream.right.ee and model.dream.left.ee are both empty')
        self.sides = sides
        self.scene_camera = scene_camera
        self.reference_frame = reference_frame
        self.checkpoint = checkpoint
        self.row_hz = row_hz
        self.execution_horizon = execution_horizon
        # reference frame -> arm base frame, per enabled side; filled by ensure_frames().
        self.base_in_ref: Dict[str, np.ndarray] = {}
        # dream.smoothing.SeamSmoother on [eef_xyz, eef_rot6, grip] per side; None = built on use.
        self._smoother = smoother

    @property
    def cameras(self) -> Dict[str, str]:
        return {'overhead': self.scene_camera, 'wrist_r': self.sides['right'].wrist_camera,
                'wrist_l': self.sides['left'].wrist_camera}

    @property
    def driven_features(self) -> List[str]:
        return [key for arm in self.sides.values() if arm.enabled
                for key in arm.ee_keys() + list(arm.hand_features)]

    def policy_config(self) -> Dict[str, Any]:
        """DreamClient.policy() config: no `ik`, so the client passes poses through unsolved."""
        return {
            'checkpoint': self.checkpoint,
            'embodiment': embodiment_config(),
            'robot': OTHER_EMBODIMENT,
            'timeout_ms': TIMEOUT_MS,
            'action_hz': self.row_hz,
            'execution_horizon': self.execution_horizon,
        }

    def ready(self) -> bool:
        return all(side in self.base_in_ref for side, arm in self.sides.items() if arm.enabled)

    def ensure_frames(self, lookup: Lookup) -> bool:
        """Fetch each enabled arm's base pose in the reference frame (static TF) once."""
        for side, arm in self.sides.items():
            if arm.enabled and side not in self.base_in_ref:
                t = lookup(self.reference_frame, arm.base_frame)
                if t is not None:
                    self.base_in_ref[side] = np.asarray(t, dtype=float)
        return self.ready()

    def state(self, state_vector: Dict[str, float]) -> Optional[Dict[str, np.ndarray]]:
        """state.* parts for the client; None until every driven arm's EE pose was measured."""
        if not self.ready():
            return None
        out: Dict[str, np.ndarray] = {}
        for side, arm in self.sides.items():
            if arm.enabled:
                ee = [float(state_vector.get(k, 0.0)) for k in arm.ee_keys()]
                if not any(ee):  # all zero = never measured (ObsBuilder seeds zeros)
                    return None
                tcp = invert(self.base_in_ref[side]) @ transform_from_pose(ee) @ arm.tool()
                hand = [float(state_vector.get(f, 0.0)) for f in arm.hand_features]
                grip = grip_from_joints(hand, arm.hand_closed, arm.hand_open)
            else:
                tcp = transform_from_pose(arm.parked_pose)
                grip = 1.0
            out[f'state.{side}_arm'] = np.zeros(MODEL_JOINTS, dtype=np.float32)
            out[f'state.{side}_gripper'] = np.asarray([grip], dtype=np.float32)
            out[f'state.{side}_grip'] = np.asarray([grip], dtype=np.float32)
            out[f'state.{side}_eef_xyz'] = tcp[:3, 3].astype(np.float32)
            out[f'state.{side}_eef_rot6'] = rot6_from_matrix(tcp[:3, :3]).astype(np.float32)
        return out

    def reset(self) -> None:
        """Forget the previous plan: a new episode's first chunk is filtered only."""
        if self._smoother is not None:
            self._smoother.reset()

    def smooth(self, action: Dict[str, Any], observation: Dict[str, Any],
               rtt_s: float) -> Dict[str, Any]:
        """
        Filter each driven side's per_key rows and join them onto the motion under way.

        On route B the client smooths nothing (docs: "smooth and join the chunks yourself"), so
        this runs the client's own route A smoother (dream.smoothing: Savitzky-Golay + velocity
        blend from the clock row = round trip x row rate) on [eef_xyz, eef_rot6, grip], anchored
        on the TCP pose the call sent. Without the dream library the rows pass unchanged.
        """
        if self._smoother is None:
            try:
                from dream.smoothing import SeamSmoother
            except ImportError:  # pixi test env: no dream library
                return action
            self._smoother = SeamSmoother(
                self.row_hz, pose_keys={f'{s}_pose': f'state.{s}_pose' for s in SIDES})
        per_key = dict(action.get('per_key') or {})
        chunks: Dict[str, np.ndarray] = {}
        anchors: Dict[str, np.ndarray] = {}
        for side, arm in self.sides.items():
            if not arm.enabled:
                continue
            xyz, rot6, grip = (np.asarray(per_key[f'action.{side}_{part}'], dtype=float)
                               for part in ('eef_xyz', 'eef_rot6', 'grip'))
            if xyz.ndim != 2 or rot6.shape != (xyz.shape[0], 6) or grip.size != xyz.shape[0]:
                return action  # steps() names the bad shape
            chunks[f'{side}_pose'] = np.hstack([xyz, rot6, grip.reshape(-1, 1)])
            anchors[f'state.{side}_pose'] = np.concatenate([
                np.asarray(observation[f'state.{side}_eef_xyz'], dtype=float),
                np.asarray(observation[f'state.{side}_eef_rot6'], dtype=float)])
        joined = self._smoother.smooth(anchors, chunks, 0.0, rtt_s)
        for key in chunks:
            side, rows = key[:-len('_pose')], np.asarray(joined[key], dtype=float)
            per_key[f'action.{side}_eef_xyz'] = rows[:, :3]
            per_key[f'action.{side}_eef_rot6'] = rows[:, 3:9]
            per_key[f'action.{side}_grip'] = np.clip(rows[:, 9], 0.0, 1.0)
        return {**action, 'per_key': per_key}

    def steps(
        self, action: Dict[str, Any], state_vector: Dict[str, float],
    ) -> List[Dict[str, float]]:
        """per_key poses -> rows of ee.<name>.* (EE link in the reference frame) + hand joints."""
        per_key = action.get('per_key') or {}
        rows: List[Dict[str, float]] = []
        for side, arm in self.sides.items():
            if not arm.enabled:
                continue
            xyz, rot6, grip = (
                np.asarray(per_key[f'action.{side}_{part}'], dtype=float)
                for part in ('eef_xyz', 'eef_rot6', 'grip'))
            if xyz.ndim != 2 or xyz.shape[1] != 3 or rot6.shape != (xyz.shape[0], 6):
                raise RuntimeError(
                    f'per_key action.{side}_eef_xyz/rot6 have shapes {xyz.shape}/{rot6.shape}')
            grip = grip.reshape(-1)
            tool_inv = invert(arm.tool())
            while len(rows) < xyz.shape[0]:
                rows.append({})
            for i in range(xyz.shape[0]):
                tcp = transform(xyz[i], matrix_from_rot6(rot6[i]))
                ee = self.base_in_ref[side] @ tcp @ tool_inv
                rows[i].update(zip(arm.ee_keys(), pose_from_transform(ee)))
                rows[i].update(zip(arm.hand_features,
                                   joints_from_grip(grip[i], arm.hand_closed, arm.hand_open)))
        return rows


def pose_embodiment_from_params(
    dream: Any, groups: Dict[str, List[str]], camera_names: List[str],
    ee_specs: Dict[str, tuple], row_hz: float, execution_horizon: int,
) -> PoseEmbodiment:
    """
    model.dream.* (ik: own) -> PoseEmbodiment, names checked against the active profile.

    ee_specs: descriptor ee name -> (ee_link frame, reference frame), the arms the servo
    bridge drives (ObsBuilder's ee_state_specs).
    """
    scene = str(dream.scene_camera)
    if scene not in camera_names:
        raise ValueError(
            f'model.dream.scene_camera {scene!r} is not an active camera: {camera_names}')
    sides: Dict[str, ArmSide] = {}
    refs = set()
    for side in SIDES:
        p = getattr(dream, side)
        ee = str(p.ee)
        if ee and ee not in ee_specs:
            raise ValueError(f'model.dream.{side}.ee {ee!r} is not a servo-driven ee pose: '
                             f'{sorted(ee_specs)} (model.action_space must be "ee")')
        hand = str(p.hand_group)
        if ee and hand not in groups:
            raise ValueError(f'model.dream.{side}.hand_group {hand!r} is not an active joint '
                             f'group: {sorted(groups)}')
        wrist = str(p.wrist_camera)
        if wrist and wrist not in camera_names:
            raise ValueError(f'model.dream.{side}.wrist_camera {wrist!r} is not an active '
                             f'camera: {camera_names}')
        ee_frame, ref = ee_specs[ee] if ee else ('', '')
        if ee:
            refs.add(ref)
        sides[side] = ArmSide(
            ee=ee, hand_features=list(groups[hand]) if ee else [],
            hand_open=[float(v) for v in p.hand_open],
            hand_closed=[float(v) for v in p.hand_closed],
            wrist_camera=wrist, base_frame=str(p.base_frame), ee_frame=ee_frame,
            tcp_xyz=_floats(p.tcp_xyz), tcp_approach=_floats(p.tcp_approach),
            tcp_jaw=_floats(p.tcp_jaw), parked_pose=_floats(p.parked_pose),
        )
    if len(refs) > 1:
        raise ValueError(f'the driven ee poses must share one reference frame, got {sorted(refs)}')
    return PoseEmbodiment(
        sides, scene, next(iter(refs)), str(dream.checkpoint), row_hz, execution_horizon)


def _floats(values: Any) -> List[float]:
    """Read a ROS list param; the schema default [0.0] stands for "unset"."""
    out = [float(v) for v in values]
    return [] if out == [0.0] else out
