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
Gripper remap: a model trained on one hand drives another.

The model's gripper feature (e.g. YUBI's ``left_right_finger_joint``) is read as a fraction between
its close and open values; this robot's hand group is commanded to the same fraction between its
own descriptor ``close`` and ``open`` states (e.g. the seven EN02-OP servos in 2-finger mode). The
measured hand maps back the same way, so the model's state input keeps its own units.
"""

from dataclasses import dataclass
from typing import Dict, List, Mapping, Optional, Sequence


@dataclass
class GripRemap:
    group: str
    feature: str            # the model's gripper feature
    model_close: float
    model_open: float
    joints: List[str]       # this hand's commanded joints
    close: List[float]
    open: List[float]       # noqa: A003 -- the descriptor's state name

    def fraction(self, model_value: float) -> float:
        span = self.model_open - self.model_close
        f = (model_value - self.model_close) / span if span else 0.0
        return min(1.0, max(0.0, f))

    def to_joints(self, model_value: float) -> List[float]:
        f = self.fraction(model_value)
        return [c + f * (o - c) for c, o in zip(self.close, self.open)]

    def from_joints(self, measured: Mapping[str, float]) -> Optional[float]:
        """Model value for the measured hand: mean fraction over the joints that move."""
        fr = [(measured[j] - c) / (o - c) for j, c, o in zip(self.joints, self.close, self.open)
              if j in measured and abs(o - c) > 1e-3]
        if not fr:
            return None
        f = min(1.0, max(0.0, sum(fr) / len(fr)))
        return self.model_close + f * (self.model_open - self.model_close)


def build_remaps(groups: Sequence[str], features: Sequence[str], model_close: Sequence[float],
                 model_open: Sequence[float],
                 states: Mapping[str, Mapping[str, Mapping[str, float]]]) -> Dict[str, GripRemap]:
    """
    One remap per group; `states[group]` holds the descriptor's ``close`` / ``open`` joint maps.

    Raises ValueError on mismatched list lengths or a state that is not numeric.
    """
    if not (len(groups) == len(features) == len(model_close) == len(model_open)):
        raise ValueError('robot.grip_remap: groups, features, model_close and model_open '
                         'need one entry per hand')
    out = {}
    for g, feat, mc, mo in zip(groups, features, model_close, model_open):
        st = states.get(g) or {}
        close, opened = st.get('close'), st.get('open')
        if not close or not opened:
            raise ValueError(f'robot.grip_remap: group {g!r} has no close/open states')
        joints = [j for j in close if j in opened]
        if any(isinstance(close[j], str) or isinstance(opened[j], str) for j in joints):
            raise ValueError(f'robot.grip_remap: {g!r} states must be numbers, not limits')
        out[g] = GripRemap(g, feat, float(mc), float(mo), joints,
                           [float(close[j]) for j in joints], [float(opened[j]) for j in joints])
    return out
