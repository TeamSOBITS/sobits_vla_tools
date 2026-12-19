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

"""Publish each predicted action chunk on ~/action_chunk for the inference visualizer."""

import json
from typing import Dict, List, Optional

from std_msgs.msg import String


def chunk_payload(steps: List[Dict[str, float]], stamp_ns: int, skipped: int, meta: dict) -> str:
    """JSON of one chunk: rows aligned to `keys`, stamped at the observation it came from."""
    keys = sorted({k for row in steps for k in row})
    rows = [[round(float(row.get(k, float('nan'))), 6) for k in keys] for row in steps]
    return json.dumps({'stamp_ns': int(stamp_ns), 'skipped': int(skipped), 'keys': keys,
                       'rows': rows, **meta}, allow_nan=True)


class ChunkFeed:
    """Owns the publisher; `meta` (frames, cameras, rate) rides along with every chunk."""

    def __init__(self, node, control_hz: float, cameras: Dict[str, str],
                 ee_frames: Optional[Dict[str, List[str]]] = None,
                 rotation: str = 'rotvec') -> None:
        """Create ~/action_chunk; cameras = name -> topic, ee_frames = side -> [tcp, ref]."""
        self._node = node
        self._pub = node.create_publisher(String, '~/action_chunk', 10)
        self._meta = {'control_hz': float(control_hz), 'cameras': dict(cameras),
                      'ee_frames': dict(ee_frames or {}), 'rotation': rotation}

    def stamp_ns(self) -> int:
        """Node clock now (sim time under use_sim_time): taken when the observation is."""
        return self._node.get_clock().now().nanoseconds

    def publish(self, steps: List[Dict[str, float]], stamp_ns: int, skipped: int) -> None:
        """Send one merged chunk; `skipped` rows had already run by the merge."""
        if steps:
            self._pub.publish(String(data=chunk_payload(steps, stamp_ns, skipped, self._meta)))
