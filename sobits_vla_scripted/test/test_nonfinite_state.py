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

"""A NaN measured state (simulator blow-up) must never reach move_group: it segfaults FCL."""

import math
import time

import pytest
from sobits_vla_scripted.moveit_client import MoveItClient, NonFiniteState
from sobits_vla_scripted.validity import ValidityMonitor


def client(joints, base_fn=None):
    mc = MoveItClient.__new__(MoveItClient)
    mc.urdf, mc.limit_margin, mc.frame = None, 1e-5, 'map'
    mc.base_joint, mc.base_fn = 'world_joint', base_fn
    mc.joints = lambda names=None: dict(joints)
    mc._valid, mc.node = None, None
    return mc


def test_finite_state_passes():
    st = client({'a': 0.1, 'b': -0.2}, base_fn=lambda: (1.0, 2.0, 0.3)).current_state()
    assert list(st.joint_state.position) == pytest.approx([0.1, -0.2])
    assert st.multi_dof_joint_state.transforms[0].translation.x == 1.0


@pytest.mark.parametrize('joints, base', [({'a': math.nan}, None),
                                          ({'a': 0.0}, (math.nan, 0.0, 0.0)),
                                          ({'a': math.inf}, (0.0, 0.0, 0.0))])
def test_nonfinite_state_raises(joints, base):
    with pytest.raises(NonFiniteState):
        client(joints, base_fn=(lambda: base) if base else None).current_state()


def test_check_validity_skips_nonfinite(monkeypatch):
    calls = []
    monkeypatch.setattr('sobits_vla_scripted.moveit_client.call_service',
                        lambda *a, **k: calls.append(a))
    assert client({'a': math.nan}).check_validity('arm') is None
    assert not calls


class FakeSession:
    def sleep(self, s):
        time.sleep(0.001)

    def now(self):
        return 0.0


def test_monitor_counts_nonfinite_and_keeps_running():
    mc = client({'a': math.nan})
    mc.check_validity = lambda *a: pytest.fail('a non-finite state was sent')
    mon = ValidityMonitor(FakeSession(), mc, 'arm', [], period=0.001)
    time.sleep(0.05)
    out = mon.stop()
    assert out['nonfinite_samples'] > 0 and out['samples'] == 0
