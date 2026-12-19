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
Inference-visualizer feed: each predicted chunk on ~/action_chunk, each sent step on ~/action_sent.

Both are JSON on std_msgs/String so any robot / action space fits without new message types.
"""

import json
import math
from typing import Dict, List, Optional

from std_msgs.msg import String


def _clean(values: Dict[str, float]) -> Dict[str, float]:
    return {k: round(float(v), 6) for k, v in values.items()
            if isinstance(v, (int, float)) and math.isfinite(float(v))}


def chunk_payload(steps: List[Dict[str, float]], stamp_ns: int, skipped: int, meta: dict,
                  state: Optional[Dict[str, float]] = None, merged_ns: int = 0) -> str:
    """JSON of one chunk: rows aligned to `keys`, stamped at the observation it came from."""
    keys = sorted({k for row in steps for k in row})
    rows = [[round(float(row.get(k, float('nan'))), 6) for k in keys] for row in steps]
    return json.dumps({'stamp_ns': int(stamp_ns), 'merged_ns': int(merged_ns or stamp_ns),
                       'skipped': int(skipped), 'keys': keys, 'rows': rows,
                       'state': _clean(state or {}), **meta}, allow_nan=True)


def sent_payload(stamp_ns: int, sent: Dict[str, float], measured: Dict[str, float]) -> str:
    """JSON of one control tick: what went to the robot and the state it was measured at."""
    return json.dumps({'stamp_ns': int(stamp_ns), 'sent': _clean(sent),
                       'measured': _clean(measured)})


class ChunkFeed:
    """Owns both publishers; `meta` (frames, cameras, topics, rate) rides along with each chunk."""

    def __init__(self, node, control_hz: float, cameras: Dict[str, str],
                 ee_frames: Optional[Dict[str, List[str]]] = None,
                 rotation: str = 'rotvec', joint_states_topic: str = '') -> None:
        """Create the topics; cameras = name -> topic, ee_frames = side -> [tcp, ref]."""
        self._node = node
        self._pub = node.create_publisher(String, '~/action_chunk', 10)
        self._sent_pub = node.create_publisher(String, '~/action_sent', 10)
        self._meta = {'control_hz': float(control_hz), 'cameras': dict(cameras),
                      'ee_frames': dict(ee_frames or {}), 'rotation': rotation,
                      'joint_states_topic': joint_states_topic}

    def stamp_ns(self) -> int:
        """Node clock now (sim time under use_sim_time): taken when the observation is."""
        return self._node.get_clock().now().nanoseconds

    def publish(self, steps: List[Dict[str, float]], stamp_ns: int, skipped: int,
                state: Optional[Dict[str, float]] = None) -> None:
        """Send one merged chunk; `skipped` rows had already run, `state` = what the model saw."""
        if steps and self._pub.get_subscription_count() > 0:
            self._pub.publish(String(data=chunk_payload(
                steps, stamp_ns, skipped, self._meta, state, self.stamp_ns())))

    def publish_sent(self, sent: Dict[str, float], measured: Dict[str, float]) -> None:
        """Send one control tick (skipped while nobody listens: it runs at the control rate)."""
        if self._sent_pub.get_subscription_count() > 0:
            self._sent_pub.publish(String(data=sent_payload(self.stamp_ns(), sent, measured)))
