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

"""Homogeneous-transform helpers on numpy only (tf_transformations breaks on NumPy 2)."""

from __future__ import annotations

import math
from typing import Sequence, Tuple

from geometry_msgs.msg import Pose, Transform
import numpy as np


def quat_to_mat(q: Sequence[float]) -> np.ndarray:
    """Quaternion (x, y, z, w) -> 3x3 rotation matrix."""
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def mat_to_quat(r: np.ndarray) -> Tuple[float, float, float, float]:
    """3x3 rotation matrix -> quaternion (x, y, z, w), w >= 0."""
    m = r
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w, x = 0.25 * s, (m[2, 1] - m[1, 2]) / s
        y, z = (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        w, x = (m[2, 1] - m[1, 2]) / s, 0.25 * s
        y, z = (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        w, x = (m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s
        y, z = 0.25 * s, (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        w, x = (m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s
        y, z = (m[1, 2] + m[2, 1]) / s, 0.25 * s
    q = (x, y, z, w) if w >= 0 else (-x, -y, -z, -w)
    return tuple(float(v) for v in q)


def rpy_to_mat(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Fixed-axis roll/pitch/yaw (URDF/SDF convention) -> 3x3."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def make_T(xyz=(0.0, 0.0, 0.0), rot=None) -> np.ndarray:
    """4x4 from a translation and a 3x3 rotation or (x, y, z, w) quaternion."""
    t = np.eye(4)
    if rot is not None:
        rot = np.asarray(rot, dtype=float)
        t[:3, :3] = quat_to_mat(rot) if rot.shape == (4,) else rot
    t[:3, 3] = xyz
    return t


def xyz_rpy_to_T(v: Sequence[float]) -> np.ndarray:
    """[x, y, z, roll, pitch, yaw] -> 4x4."""
    return make_T(v[:3], rpy_to_mat(*v[3:6]))


def yaw_of(t: np.ndarray) -> float:
    """Heading of a 4x4 (or 3x3) rotation about z."""
    return math.atan2(t[1, 0], t[0, 0])


def tilt_of(t: np.ndarray) -> float:
    """Angle between the local z axis and world z, rad."""
    return math.acos(max(-1.0, min(1.0, t[2, 2])))


def inv(t: np.ndarray) -> np.ndarray:
    """Inverse of a rigid 4x4."""
    r = t[:3, :3].T
    out = np.eye(4)
    out[:3, :3] = r
    out[:3, 3] = -r @ t[:3, 3]
    return out


def pose_to_T(p: Pose) -> np.ndarray:
    o = p.orientation
    return make_T((p.position.x, p.position.y, p.position.z), (o.x, o.y, o.z, o.w))


def transform_to_T(tf: Transform) -> np.ndarray:
    r, t = tf.rotation, tf.translation
    return make_T((t.x, t.y, t.z), (r.x, r.y, r.z, r.w))


def T_to_pose(t: np.ndarray) -> Pose:
    p = Pose()
    p.position.x, p.position.y, p.position.z = (float(v) for v in t[:3, 3])
    o = p.orientation
    o.x, o.y, o.z, o.w = mat_to_quat(t[:3, :3])
    return p


def T_to_list(t: np.ndarray, ndigits: int = 4) -> list:
    """[x, y, z, yaw] summary for logs."""
    return [round(float(v), ndigits) for v in (*t[:3, 3], yaw_of(t))]


def angle_diff(a: float, b: float) -> float:
    return math.atan2(math.sin(a - b), math.cos(a - b))
