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

"""Simulator overlays: entity paths per simulator and bounds of movable static-config entities."""

import math

import numpy as np
from sobits_vla_scripted.run_pick import entities
from sobits_vla_scripted.scene import SimInterfacesScene
from sobits_vla_scripted.transforms import make_T, rpy_to_mat


def scene(static, poses=None):
    sc = SimInterfacesScene.__new__(SimInterfacesScene)
    sc.static, sc.entities, sc.guard = static, {}, ()
    if poses is not None:
        sc.get_pose = poses.get
    return sc


def test_local_bounds_follow_the_pose():
    T = make_T((1.0, 2.0, 0.0), rpy_to_mat(0.0, 0.0, math.pi / 2))
    sc = scene({'bin': {'local_bounds': [[-0.2, -0.1, 0.0], [0.2, 0.1, 0.4]]}}, {'bin': T})
    lo, hi = sc.get_bounds('bin')
    assert np.allclose(lo, [0.9, 1.8, 0.0]) and np.allclose(hi, [1.1, 2.2, 0.4])


def test_local_bounds_without_pose_is_none():
    sc = scene({'bin': {'local_bounds': [[0, 0, 0], [1, 1, 1]]}}, {})
    assert sc.get_bounds('bin') is None


def test_world_bounds_win():
    sc = scene({'shelf': {'bounds': [[0, 0, 0], [1, 2, 3]],
                          'local_bounds': [[5, 5, 5], [6, 6, 6]]}}, {})
    lo, hi = sc.get_bounds('shelf')
    assert list(lo) == [0, 0, 0] and list(hi) == [1, 2, 3]


def test_sim_entities_overlay_task_entities():
    task = {'object': {'name': 'can', 'entity': {'path': '/can', 'body': '/can/body', 'uri': 'u'}},
            'obstacles': [{'name': 'bin', 'entity': {'path': '/arena/bin'}}, {'name': 'walls'}]}
    robot = {'sim': {'entities': {'robot': {'path': '/r'}, 'can': {'path': 'can', 'body': 'can'},
                                  'bin': {'path': 'bin'}}}}
    ents = entities(robot, task)
    assert ents['can'] == {'path': 'can', 'body': 'can', 'uri': 'u'}
    assert ents['bin'] == {'path': 'bin'} and ents['robot'] == {'path': '/r'}
    assert 'walls' not in ents
    assert task['object']['entity']['path'] == '/can'      # the task config is not modified


def test_isaac_entities_unchanged():
    task = {'object': {'name': 'can', 'entity': {'path': '/can'}}, 'obstacles': []}
    robot = {'sim': {'entities': {'robot': {'path': '/r'}}}}
    assert entities(robot, task) == {'can': {'path': '/can'}, 'robot': {'path': '/r'}}
