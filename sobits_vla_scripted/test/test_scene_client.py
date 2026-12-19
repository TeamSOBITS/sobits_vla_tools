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

"""SimInterfacesScene on sobits_sim_worlds' SceneClient: ids, guards, paused teleports (fake)."""

import math
from types import SimpleNamespace

import numpy as np
import pytest
from sobits_vla_scripted.scene import make_scene, SimInterfacesScene
from sobits_vla_scripted.transforms import make_T, rpy_to_mat


class FakeClient:
    def __init__(self, sim='isaac'):
        from sobits_sim_worlds.sim_control import profiles
        self.profile = profiles.profile(sim)
        self.aliases, self.calls, self.poses, self.registered = {}, [], {}, {}

    def alias(self, name, path, body=None):
        self.aliases[name] = (path, body or path)

    def register(self, name, uri):
        self.registered[name] = uri

    def get_pose(self, name):
        return self.poses.get(name)

    def set_pose(self, name, pose):
        self.calls.append(('set_pose', name))
        self.poses[name] = pose
        return True

    def set_paused(self, paused):
        self.calls.append(('paused', paused))
        return True

    def spawn(self, name, uri, pose):
        self.calls.append(('spawn', name, uri))
        return True

    def exists(self, name):
        return name in self.poses

    def get_twist(self, name):
        return (1.0, 0.0, 0.0), (0.0, 0.0, 0.5)

    def get_bounds(self, name):
        return (0.0, 0.0, 0.0), (1.0, 1.0, 1.0)


def make(sim='isaac', **kw):
    client = FakeClient(sim)
    ents = {'robot_body': {'path': '/r', 'body': '/r/Geometry/base_footprint'},
            'can': {'path': '/can', 'body': '/can/body', 'uri': 'can.usda'}}
    sn = SimpleNamespace(node=None, cb=None)
    return SimInterfacesScene(sn, ents, guard_prefixes=['/r/Geometry/'],
                              teleport_only=['/r/Geometry/base_footprint'], client=client,
                              **kw), client


def test_ids_and_pose_roundtrip():
    sc, client = make()
    T = make_T((1.0, 2.0, 0.1), rpy_to_mat(0.0, 0.0, math.pi / 2))
    assert sc.set_pose('can', T) and client.aliases['can'] == ('/can', '/can/body')
    assert np.allclose(sc.get_pose('can'), T)
    lin, ang = sc.get_twist('can')
    assert lin[0] == 1.0 and ang[2] == 0.5
    lo, hi = sc.get_bounds('can')
    assert list(hi) == [1.0, 1.0, 1.0]
    assert sc.spawn('can', T) and client.calls[-1] == ('spawn', 'can', 'can.usda')
    assert sc.exists('can') and not sc.exists('other')


@pytest.mark.parametrize('sim', ['isaac', 'gz', 'mujoco'])
def test_neutral_names(sim):
    """
    Address a task entity without a path by its simulator name, its uri registered.

    The client maps that name per simulator (profile naming).
    """
    client = FakeClient(sim)
    ents = {'bin': {'name': 'kitchen_trashbin'},
            'can': {'name': 'tomato_soup_can', 'uri': 'model://ycb_010_tomato_soup_can'}}
    sc = SimInterfacesScene(SimpleNamespace(node=None, cb=None), ents, client=client)
    T = make_T((1.0, 0.0, 0.0))
    assert sc.set_pose('can', T) and sc.set_pose('bin', T)
    assert client.calls == [('set_pose', 'tomato_soup_can'), ('set_pose', 'kitchen_trashbin')]
    assert client.aliases == {}
    assert client.registered == {'tomato_soup_can': 'model://ycb_010_tomato_soup_can'}
    assert np.allclose(sc.get_pose('can'), T)
    assert sc.spawn('can', T)
    assert client.calls[-1] == ('spawn', 'tomato_soup_can', 'model://ycb_010_tomato_soup_can')


def test_guard_allows_only_the_paused_teleport():
    sc, client = make()
    with pytest.raises(PermissionError):
        sc.get_pose('robot_body')
    with pytest.raises(PermissionError):
        sc.set_pose('robot_body', make_T((0.0, 0.0, 0.0)))
    assert sc.teleport_paused('robot_body', make_T((1.0, 0.0, 0.0)))
    assert client.calls == [('paused', True), ('set_pose', 'robot_body'), ('paused', False)]
    assert client.aliases['robot_body'] == ('/r', '/r/Geometry/base_footprint')


@pytest.mark.parametrize('sim', ['gz', 'mujoco'])
def test_no_pause_where_the_simulator_teleports_while_running(sim):
    sc, client = make(sim)
    assert sc.teleport_paused('robot_body', make_T((1.0, 0.0, 0.0)))
    assert client.calls == [('set_pose', 'robot_body')]


def test_no_pause_when_disabled():
    sc, client = make(pause_teleport=False)
    assert sc.teleport_paused('robot_body', make_T((1.0, 0.0, 0.0)))
    assert client.calls == [('set_pose', 'robot_body')]


def test_unknown_backend():
    with pytest.raises(ValueError):
        make_scene(SimpleNamespace(node=None, cb=None),
                   {'backend': 'simulation_interfaces', 'entities': {}})
