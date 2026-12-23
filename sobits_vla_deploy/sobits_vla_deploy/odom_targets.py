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
"""EE targets fixed in the odometry frame, for a tracker that moves the base (sobits_wbc)."""

from typing import Any, Callable, Dict, List, Optional

import numpy as np
from scipy.spatial.transform import Rotation
from sobits_vla_common.geometry import rpy_to_quat
from sobits_vla_common.robot_descriptor import EE_ROTATION_AXES


def transform_matrix(transform: Any) -> np.ndarray:
    """4x4 of a geometry_msgs Transform."""
    t, q = transform.translation, transform.rotation
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    T[:3, 3] = [t.x, t.y, t.z]
    return T


def pose_matrix(values: List[float], rotation: str) -> np.ndarray:
    """4x4 of [x, y, z, <3 rotation axes>]."""
    T = np.eye(4)
    T[:3, :3] = (Rotation.from_rotvec(values[3:]) if rotation == 'rotvec'
                 else Rotation.from_quat(rpy_to_quat(*values[3:]))).as_matrix()
    T[:3, 3] = values[:3]
    return T


def pose_values(T: np.ndarray, rotation: str) -> List[float]:
    """[x, y, z, <3 rotation axes>] of a 4x4."""
    R = Rotation.from_matrix(T[:3, :3])
    angles = R.as_rotvec() if rotation == 'rotvec' else R.as_euler('xyz')
    return [float(v) for v in (*T[:3, 3], *angles)]


class OdomTargets:
    """
    Moves ee.<arm>.* values between the EE reference frame and the odometry frame.

    The policy's poses are relative to where the robot was when it saw the scene. The base moves
    while a chunk plays, so each chunk is converted once, with the pose of that moment.
    """

    def __init__(self, arms: List[str], reference_frame: str, odom_frame: str, rotation: str,
                 tf_buffer: Any):
        self.reference_frame = reference_frame
        self.odom_frame = odom_frame
        self.rotation = rotation
        self._keys = [[f'ee.{arm}.{ax}' for ax in EE_ROTATION_AXES[rotation]] for arm in arms]
        self._tf_buffer = tf_buffer

    def reference_pose(self, frame: str = '') -> Optional[np.ndarray]:
        """Return the newest 4x4 of the reference frame (or frame) in odom, None without TF."""
        from rclpy.time import Time

        try:
            tf = self._tf_buffer.lookup_transform(
                self.odom_frame, frame or self.reference_frame, Time())
        except Exception:  # noqa: BLE001 -- tf2 raises several types
            return None
        return transform_matrix(tf.transform)

    def convert(self, values: Dict[str, float], T: np.ndarray) -> Dict[str, float]:
        """Copy of values with every complete ee pose multiplied by T from the left."""
        out = dict(values)
        for keys in self._keys:
            if all(k in values for k in keys):
                pose = T @ pose_matrix([float(values[k]) for k in keys], self.rotation)
                out.update(zip(keys, pose_values(pose, self.rotation)))
        return out

    def anchor(self) -> Optional[Callable[[List[Dict[str, float]]], List[Dict[str, float]]]]:
        """Return the chunk converter for an observation taken now, or None without TF."""
        T = self.reference_pose()
        return None if T is None else (lambda steps: [self.convert(s, T) for s in steps])

    def to_odom(self, values: Dict[str, float]) -> Optional[Dict[str, float]]:
        """Convert values in the reference frame of now, None without TF."""
        T = self.reference_pose()
        return None if T is None else self.convert(values, T)

    def to_reference(self, values: Dict[str, float]) -> Optional[Dict[str, float]]:
        """Convert odometry values to the reference frame of now, None without TF."""
        T = self.reference_pose()
        return None if T is None else self.convert(values, np.linalg.inv(T))
