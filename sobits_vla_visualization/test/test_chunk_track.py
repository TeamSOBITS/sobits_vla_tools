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

import json
import math

import numpy as np
import pytest
from sobits_vla_visualization.chunk_track import (
    Chunk, grip_color, grip_fraction, quat_to_matrix, rotation_error_rad, rotvec_to_matrix)


def _payload(rows, keys, hz=10.0, stamp=5_000_000_000):
    return json.dumps({'stamp_ns': stamp, 'skipped': 1, 'keys': keys, 'rows': rows,
                       'control_hz': hz, 'cameras': {'hand_right_camera': '/c'},
                       'ee_frames': {'right': ['tcp_r', 'base_footprint']}})


KEYS = ['ee.right.x', 'ee.right.y', 'ee.right.z', 'ee.right.rx', 'ee.right.ry', 'ee.right.rz',
        'right_right_finger_joint']


def test_parses_rows_sides_and_frames():
    c = Chunk.from_json(_payload([[0.1, 0.2, 0.3, 0, 0, 0, 0.5]] * 3, KEYS))
    assert c.sides() == ['right']
    assert c.positions('right').shape == (3, 3)
    assert c.grip_key('right') == 'right_right_finger_joint'
    assert c.ee_frames['right'] == ['tcp_r', 'base_footprint']
    assert c.skipped == 1


def test_a_side_without_xyz_is_not_drawn():
    c = Chunk.from_json(_payload([[0.1, 0.5]], ['ee.left.x', 'left_right_finger_joint']))
    assert c.sides() == []


def test_row_due_follows_the_control_rate():
    c = Chunk.from_json(_payload([[i, 0, 0, 0, 0, 0, 0] for i in range(5)], KEYS, hz=10.0))
    assert c.row_index_at(c.stamp_ns - 1) is None
    assert c.row_index_at(c.stamp_ns) == 0
    assert c.row_index_at(c.stamp_ns + 250_000_000) == 2
    assert c.row_index_at(c.stamp_ns + 500_000_000) is None
    step = 100_000_000
    assert list(c.times_ns() - c.stamp_ns) == [0, step, 2 * step, 3 * step, 4 * step]


def test_rotvec_and_quaternion_agree():
    rv = [0.0, 0.0, math.pi / 2]
    q = (0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))
    assert np.allclose(rotvec_to_matrix(rv), quat_to_matrix(*q))
    assert rotation_error_rad(np.eye(3), rotvec_to_matrix(rv)) == pytest.approx(math.pi / 2)


def test_grip_fraction_closed_end_is_the_limit_nearer_zero():
    limits = (-0.115, 0.94)
    assert grip_fraction(-0.115, limits) == 0.0
    assert grip_fraction(0.94, limits) == 1.0
    assert grip_fraction(5.0, limits) == 1.0
    assert grip_color(0.0)[0] > grip_color(0.0)[1]
    assert grip_color(1.0)[1] > grip_color(1.0)[0]
