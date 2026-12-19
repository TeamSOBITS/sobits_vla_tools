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

"""Pure helpers for one predicted action chunk (no ROS, no Rerun): parse, time, look up rows."""

from dataclasses import dataclass, field
import json
import math
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

EE_AXES = ('x', 'y', 'z', 'rx', 'ry', 'rz')


@dataclass
class Chunk:
    """One chunk from the deploy ~/action_chunk feed; row i is due at t0 + i / control_hz."""

    stamp_ns: int
    skipped: int
    keys: List[str]
    rows: np.ndarray
    control_hz: float
    cameras: Dict[str, str] = field(default_factory=dict)
    ee_frames: Dict[str, List[str]] = field(default_factory=dict)
    rotation: str = 'rotvec'

    merged_ns: int = 0
    state: Dict[str, float] = field(default_factory=dict)
    joint_states_topic: str = ''

    @classmethod
    def from_json(cls, text: str) -> 'Chunk':
        d = json.loads(text)
        rows = np.asarray(d.get('rows') or [], dtype=float).reshape(-1, len(d.get('keys') or []))
        return cls(int(d['stamp_ns']), int(d.get('skipped', 0)), list(d['keys']), rows,
                   float(d.get('control_hz') or 10.0), dict(d.get('cameras') or {}),
                   dict(d.get('ee_frames') or {}), str(d.get('rotation') or 'rotvec'),
                   int(d.get('merged_ns') or d['stamp_ns']), dict(d.get('state') or {}),
                   str(d.get('joint_states_topic') or ''))

    def all_sides(self) -> List[str]:
        """Every EE the robot declares (ee_frames) plus any the chunk predicts directly."""
        return sorted(set(self.ee_frames) | set(self.sides()))

    def row(self, i: int) -> Dict[str, float]:
        return {k: float(v) for k, v in zip(self.keys, self.rows[i]) if np.isfinite(v)}

    def sides(self) -> List[str]:
        """EE names with a full x, y, z triple in the chunk (e.g. left, right)."""
        names = {k.split('.')[1] for k in self.keys if k.startswith('ee.') and k.count('.') == 2}
        return sorted(n for n in names if all(f'ee.{n}.{a}' in self.keys for a in 'xyz'))

    def column(self, key: str) -> Optional[np.ndarray]:
        return self.rows[:, self.keys.index(key)] if key in self.keys else None

    def positions(self, side: str) -> np.ndarray:
        """(N, 3) predicted TCP positions in the EE reference frame."""
        return np.stack([self.column(f'ee.{side}.{a}') for a in 'xyz'], axis=1)

    def rotvecs(self, side: str) -> Optional[np.ndarray]:
        cols = [self.column(f'ee.{side}.{a}') for a in ('rx', 'ry', 'rz')]
        return None if any(c is None for c in cols) else np.stack(cols, axis=1)

    def joint_keys(self) -> List[str]:
        """Non-EE action keys (fingers, joints, base)."""
        return [k for k in self.keys if not k.startswith('ee.')]

    def grip_key(self, side: str) -> Optional[str]:
        """First gripper key naming the side (left_right_finger_joint, hand_left_joint)."""
        grips = [k for k in self.joint_keys() if is_grip_key(k)]
        return next((k for k in grips if k.startswith(f'{side}_')),
                    next((k for k in grips if f'_{side}' in k or f'{side}_' in k), None))

    def times_ns(self) -> np.ndarray:
        step = 1e9 / max(self.control_hz, 1e-6)
        return self.stamp_ns + np.round(np.arange(len(self.rows)) * step).astype(np.int64)

    def row_index_at(self, t_ns: int) -> Optional[int]:
        """Row due at t_ns (last row whose time has come); None before or past the chunk."""
        if not len(self.rows) or t_ns < self.stamp_ns:
            return None
        i = int((t_ns - self.stamp_ns) * self.control_hz // 1e9)
        return i if i < len(self.rows) else None


def ee_pose_from(values: Dict[str, float], side: str) -> Optional[np.ndarray]:
    """4x4 TCP pose from ee.<side>.{x,y,z,rx,ry,rz} keys (rotation identity if absent)."""
    if not all(f'ee.{side}.{a}' in values for a in 'xyz'):
        return None
    m = np.eye(4)
    m[:3, 3] = [values[f'ee.{side}.{a}'] for a in 'xyz']
    if all(f'ee.{side}.{a}' in values for a in ('rx', 'ry', 'rz')):
        m[:3, :3] = rotvec_to_matrix([values[f'ee.{side}.{a}'] for a in ('rx', 'ry', 'rz')])
    return m


def is_grip_key(key: str) -> bool:
    """Gripper / hand joints by name (finger, grip, hand), plotted apart from arm joints."""
    k = key.lower()
    return any(t in k for t in ('finger', 'grip', 'hand'))


def rotvec_to_matrix(rv: Sequence[float]) -> np.ndarray:
    """Rodrigues: axis-angle vector -> 3x3 rotation."""
    v = np.asarray(rv, dtype=float)
    angle = float(np.linalg.norm(v))
    if angle < 1e-9:
        return np.eye(3)
    k = v / angle
    kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(angle) * kx + (1 - math.cos(angle)) * kx @ kx


def quat_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rotation_error_rad(a: np.ndarray, b: np.ndarray) -> float:
    """Angle of a^T b."""
    c = (np.trace(a.T @ b) - 1.0) / 2.0
    return float(math.acos(max(-1.0, min(1.0, c))))


def grip_fraction(value: float, limits: Optional[Tuple[float, float]]) -> float:
    """0 = closed end, 1 = open end of the joint range (closed = the limit nearer 0)."""
    if limits is None or limits[0] == limits[1]:
        return 0.5
    lo, hi = limits
    closed, opened = (lo, hi) if abs(lo) <= abs(hi) else (hi, lo)
    return float(min(1.0, max(0.0, (value - closed) / (opened - closed))))


def grip_color(fraction: float) -> Tuple[int, int, int]:
    """Colour a gripper fraction: closed red -> open green."""
    f = min(1.0, max(0.0, fraction))
    return int(230 * (1 - f) + 40 * f), int(60 * (1 - f) + 200 * f), 60
