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
Offline TF tree for resolving frame chains from recorded /tf and /tf_static topics.

Uses binary search (bisect) for O(log n) temporal lookups on dynamic transforms.
"""

from __future__ import annotations

import bisect
from dataclasses import dataclass, field

import numpy as np
from scipy.spatial.transform import Rotation


@dataclass
class _DynamicEntry:
    """
    Time-sorted list of transforms for a single child frame.

    Attributes
    ----------
    stamps : list[int]
        List of nanosecond timestamps.
    parents : list[str]
        List of parent frame names.
    matrices : list[np.ndarray]
        List of 4x4 matrices.

    """

    stamps: list[int] = field(default_factory=list)
    parents: list[str] = field(default_factory=list)
    matrices: list[np.ndarray] = field(default_factory=list)

    def insert(self, stamp_ns: int, parent: str, mat: np.ndarray) -> None:
        """Insert a transform at stamp_ns."""
        idx = bisect.bisect_right(self.stamps, stamp_ns)
        self.stamps.insert(idx, stamp_ns)
        self.parents.insert(idx, parent)
        self.matrices.insert(idx, mat)

    def query(
        self, stamp_ns: int, max_age_ns: int | None = None
    ) -> tuple[str, np.ndarray] | None:
        """
        Return (parent, matrix) for the latest entry at or before *stamp_ns*.

        If stamp_ns precedes all recorded entries (e.g. first bag frame arrives before
        the first /tf message in message order), fall back to the earliest entry so that
        static-ish transforms (robot description, fixed joints) still resolve rather than
        causing a spurious lookup failure. With *max_age_ns*, an entry farther than that
        from stamp_ns (a /tf dropout, or a stamp past the end of the recording) is a
        miss rather than a held pose.
        """
        idx = self.index(stamp_ns, max_age_ns)
        return None if idx is None else (self.parents[idx], self.matrices[idx])

    def index(self, stamp_ns: int, max_age_ns: int | None = None) -> int | None:
        """Index of the entry query() returns, or None on a miss."""
        idx = bisect.bisect_right(self.stamps, stamp_ns) - 1
        if idx < 0:
            if not self.stamps:
                return None
            if max_age_ns is not None and self.stamps[0] - stamp_ns > max_age_ns:
                return None
            return 0
        if max_age_ns is not None and stamp_ns - self.stamps[idx] > max_age_ns:
            return None
        return idx


def _msg_to_mat(transform) -> np.ndarray:
    """Convert geometry_msgs/Transform to 4x4 homogeneous matrix."""
    q = transform.rotation
    t = transform.translation
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    mat[0, 3], mat[1, 3], mat[2, 3] = t.x, t.y, t.z
    return mat


def mat_to_pose6d(mat: np.ndarray) -> np.ndarray:
    """Convert 4x4 homogeneous matrix to [x, y, z, roll, pitch, yaw] (float32)."""
    xyz = mat[:3, 3].astype(np.float32)
    rpy = Rotation.from_matrix(mat[:3, :3]).as_euler('xyz').astype(np.float32)
    return np.concatenate([xyz, rpy])


def mat_to_pose6d_rotvec(mat: np.ndarray) -> np.ndarray:
    """Convert 4x4 homogeneous matrix to [x, y, z, rx, ry, rz] axis-angle (float32)."""
    xyz = mat[:3, 3].astype(np.float32)
    rotvec = Rotation.from_matrix(mat[:3, :3]).as_rotvec().astype(np.float32)
    return np.concatenate([xyz, rotvec])


def mat_to_pose7d(mat: np.ndarray) -> np.ndarray:
    """Convert 4x4 homogeneous matrix to [x, y, z, qx, qy, qz, qw] (float32)."""
    xyz = mat[:3, 3].astype(np.float32)
    quat = Rotation.from_matrix(mat[:3, :3]).as_quat().astype(np.float32)
    return np.concatenate([xyz, quat])


class OfflineTFTree:
    """
    Reads /tf and /tf_static messages and resolves arbitrary frame chains.

    Usage::

        tree = OfflineTFTree()
        for connection, timestamp, rawdata in reader.messages(connections=tf_conns):
            msg = reader.deserialize(rawdata, connection.msgtype)
            tree.ingest(msg, is_static=(connection.topic == '/tf_static'))

        mat = tree.resolve('base_link', 'hand_palm_link', stamp_ns)
        pose = mat_to_pose6d(mat)
    """

    def __init__(self, max_age_ns: int | None = None) -> None:
        """Initialize empty caches; *max_age_ns* bounds how stale a dynamic transform may be."""
        self._static: dict[str, tuple[str, np.ndarray]] = {}
        self._dynamic: dict[str, _DynamicEntry] = {}
        self._max_age_ns = max_age_ns

    def ingest(self, tf_msg, *, is_static: bool) -> None:
        """Add all transforms from a tf2_msgs/TFMessage."""
        for ts in tf_msg.transforms:
            child = ts.child_frame_id.lstrip('/')
            parent = ts.header.frame_id.lstrip('/')
            mat = _msg_to_mat(ts.transform)

            if is_static:
                self._static[child] = (parent, mat)
            else:
                entry = self._dynamic.setdefault(child, _DynamicEntry())
                entry.insert(
                    ts.header.stamp.sec * 1_000_000_000 + ts.header.stamp.nanosec,
                    parent, mat,
                )

    def resolve(
        self, target: str, source: str, stamp_ns: int, *, max_depth: int = 64
    ) -> np.ndarray | None:
        """
        Walk from *source* up the tree to *target*, returning the 4x4 transform.

        Returns ``None`` when the chain cannot be completed (missing frames).
        *max_depth* guards against cycles in malformed TF trees.
        """
        walk = self._walk(target, source, stamp_ns, max_depth)
        if walk is None:
            return None
        chain = walk[0]
        if not chain:
            return np.eye(4, dtype=np.float64)

        # Compose child->parent matrices root-to-leaf: this already is
        # T(target<-source), no inversion needed.
        composed = chain[-1]
        for mat in reversed(chain[:-1]):
            composed = composed @ mat
        return composed

    def newest_stamp(
        self, target: str, source: str, stamp_ns: int, *, max_depth: int = 64
    ) -> int | None:
        """Stamp of the newest dynamic sample resolve() uses; None = static chain or no chain."""
        walk = self._walk(target, source, stamp_ns, max_depth)
        return None if walk is None else walk[1]

    def _walk(self, target: str, source: str, stamp_ns: int, max_depth: int):
        """(child->parent matrices from source up to target, newest dynamic stamp) or None."""
        chain: list[np.ndarray] = []
        newest = None
        current = source
        for _ in range(max_depth):
            if current == target:
                return chain, newest
            entry = self._dynamic.get(current)
            idx = None if entry is None else entry.index(stamp_ns, self._max_age_ns)
            if idx is not None:
                parent, mat = entry.parents[idx], entry.matrices[idx]
                newest = entry.stamps[idx] if newest is None else max(newest, entry.stamps[idx])
            elif current in self._static:
                parent, mat = self._static[current]
            else:
                return None
            chain.append(mat)
            current = parent
        return None  # depth exceeded
