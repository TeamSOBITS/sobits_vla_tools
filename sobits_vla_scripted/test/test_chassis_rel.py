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

"""Reset teleport targets (want * inv(rel)) for both simulator teleports."""

import numpy as np

from sobits_vla_scripted.base_drive import ChassisPose


def _chassis(pose, keeps_offset, ref=np.eye(4)):
    c = ChassisPose.__new__(ChassisPose)
    c.source, c.ref, c.keeps_offset = 'odometry_topic', ref, keeps_offset
    c.pose = lambda: pose
    return c


def _driven():
    T = np.eye(4)
    T[:3, 3] = [0.6, -0.5, 0.0]
    return T


def test_teleport_setting_the_pose_targets_the_pose_itself():
    """MuJoCo: a drive since ref must not shift the target."""
    assert np.array_equal(_chassis(_driven(), False).rel(), np.eye(4))


def test_teleport_keeping_the_offset_subtracts_the_drive():
    """Isaac: the chassis keeps the drive since ref from the moved xform."""
    assert np.allclose(_chassis(_driven(), True).rel(), _driven())


def test_nonfinite_pose_stays_nonfinite():
    """run_pick stops on a non-finite rel (physics invalid)."""
    bad = np.full((4, 4), np.nan)
    for keeps in (True, False):
        assert not np.all(np.isfinite(_chassis(bad, keeps).rel()))
