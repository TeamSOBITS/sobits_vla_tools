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

"""Minimal URDF forward kinematics (numpy only): link poses from joint values."""

from dataclasses import dataclass
import math
from typing import Dict, List, Optional, Tuple
import xml.etree.ElementTree as ET

import numpy as np


def _rpy_matrix(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), \
        math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_angle(axis: np.ndarray, angle: float) -> np.ndarray:
    k = axis / (np.linalg.norm(axis) or 1.0)
    kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(angle) * kx + (1 - math.cos(angle)) * kx @ kx


def _floats(text: Optional[str], n: int = 3) -> List[float]:
    return [float(v) for v in text.split()] if text else [0.0] * n


@dataclass
class Joint:
    """One URDF joint: origin (parent -> joint frame), axis and type."""

    name: str
    type: str  # noqa: A003 -- the URDF attribute name
    parent: str
    child: str
    origin: np.ndarray
    axis: np.ndarray
    mimic: Optional[Tuple[str, float, float]] = None

    def transform(self, value: float = 0.0, pose: Optional[np.ndarray] = None) -> np.ndarray:
        """Parent -> child at `value` (rad / m); floating joints take a 4x4 `pose` instead."""
        if self.type == 'floating':
            return self.origin @ (pose if pose is not None else np.eye(4))
        m = np.eye(4)
        if self.type in ('revolute', 'continuous'):
            m[:3, :3] = _axis_angle(self.axis, value)
        elif self.type == 'prismatic':
            m[:3, 3] = self.axis / (np.linalg.norm(self.axis) or 1.0) * value
        return self.origin @ m


class Kinematics:
    """Joint tree of one URDF; poses are relative to any of its links."""

    def __init__(self, urdf_xml: str) -> None:
        root = ET.fromstring(urdf_xml)
        self.joints: Dict[str, Joint] = {}
        for j in root.findall('joint'):
            o = j.find('origin')
            origin = np.eye(4)
            if o is not None:
                origin[:3, :3] = _rpy_matrix(*_floats(o.get('rpy')))
                origin[:3, 3] = _floats(o.get('xyz'))
            a = j.find('axis')
            m = j.find('mimic')
            mimic = (m.get('joint'), float(m.get('multiplier', 1.0)),
                     float(m.get('offset', 0.0))) if m is not None else None
            self.joints[j.get('name')] = Joint(
                j.get('name'), j.get('type'), j.find('parent').get('link'),
                j.find('child').get('link'), origin,
                np.array(_floats(a.get('xyz') if a is not None else '1 0 0')), mimic)
        self.by_child = {j.child: j for j in self.joints.values()}
        links = {lk.get('name') for lk in root.findall('link')}
        roots = sorted(links - set(self.by_child))
        self.root = roots[0] if roots else ''

    def value(self, joint: Joint, values: Dict[str, float]) -> float:
        if joint.mimic is not None:
            src, mult, off = joint.mimic
            return mult * values.get(src, 0.0) + off
        return values.get(joint.name, 0.0)

    def chain(self, link: str) -> List[Joint]:
        """Joints from the root down to `link`."""
        out = []
        while link in self.by_child:
            j = self.by_child[link]
            out.append(j)
            link = j.parent
        return out[::-1]

    def pose(self, link: str, values: Dict[str, float],
             floating: Optional[Dict[str, np.ndarray]] = None) -> np.ndarray:
        """Root -> link."""
        m = np.eye(4)
        for j in self.chain(link):
            m = m @ j.transform(self.value(j, values), (floating or {}).get(j.name))
        return m

    def relative(self, base: str, tip: str, values: Dict[str, float],
                 floating: Optional[Dict[str, np.ndarray]] = None) -> np.ndarray:
        """Pose of `tip` in `base` (both links of this URDF)."""
        return np.linalg.inv(self.pose(base, values, floating)) @ self.pose(tip, values, floating)

    def has(self, link: str) -> bool:
        return link == self.root or link in self.by_child
