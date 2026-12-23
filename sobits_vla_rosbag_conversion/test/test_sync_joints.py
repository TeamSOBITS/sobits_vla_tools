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

"""Commanded joint actions around a feature's first command (sync.joints.synthesize_action)."""

from sobits_vla_rosbag_conversion.sync.joints import synthesize_action


def _act(t):
    # gripper measured open (0.77) until 2.0 s, closing to 0.37 by 3.0 s;
    # first in-bag command: close (0.02) at 2.0 s
    pos = [(0.0, {'f': 0.77}), (2.0, {'f': 0.77}), (3.0, {'f': 0.37})]
    cmd = {'f': [(2.0, {'f': 0.02}), (5.0, {'f': 0.77})]}
    return synthesize_action(t, 10.0, ['f'], cmd, {'f': [2.0, 5.0]}, pos, [0.0, 2.0, 3.0])[0]


def test_measured_state_holds_before_the_first_command():
    assert abs(_act(0.5) - 0.77) < 1e-9   # not the later close back-filled


def test_commands_hold_from_their_stamp():
    assert _act(2.0) == 0.02 and _act(4.9) == 0.02 and _act(5.0) == 0.77
