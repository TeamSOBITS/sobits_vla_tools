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
Simulator-agnostic ground-truth scene access over simulation_interfaces.

Entities are addressed by a logical name from the config; each backend maps it to its own
identifiers. One client, sobits_sim_worlds' SceneClient, serves Isaac Sim
(isaacsim.ros2.sim_control), Gazebo (ros_gz_sim gzserver) and MuJoCo (mujoco_ros2_control's
mujoco_sim_server). What a simulator cannot answer (Gazebo has no bounds service, MuJoCo no
static-body poses) comes from sim.static.

Isaac: any state/bounds query of a prim inside a robot articulation makes Isaac re-parse
the robot and kills its ros2_control physics view, so such paths are refused (guard).
"""

from __future__ import annotations

import abc
from typing import Dict, Optional, Sequence, Tuple

import numpy as np

from .transforms import make_T, mat_to_quat, rpy_to_mat

# Off-arena parking slots; deleting a physics prim while playing breaks Isaac's views.
PARK_XYZ, PARK_STEP = (20.0, 20.0, 0.05), 0.3


class SimScene(abc.ABC):
    """Ground-truth poses (4x4 in the simulator world frame) and entity control."""

    @abc.abstractmethod
    def get_pose(self, name: str) -> Optional[np.ndarray]:
        """World pose of the entity's moving body."""

    @abc.abstractmethod
    def get_twist(self, name: str) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        """(linear, angular) velocity of the moving body."""

    @abc.abstractmethod
    def get_bounds(self, name: str) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        """World axis-aligned (min, max) corners."""

    @abc.abstractmethod
    def set_pose(self, name: str, T: np.ndarray) -> bool:
        """Teleport with zero velocity."""

    @abc.abstractmethod
    def spawn(self, name: str, T: np.ndarray) -> bool:
        """Spawn from the configured model; teleports when it already exists."""

    @abc.abstractmethod
    def exists(self, name: str) -> bool:
        """Return True when the simulator knows the entity."""

    def teleport_paused(self, name: str, T: np.ndarray) -> bool:
        """Pause, teleport, play (the only safe robot teleport); default: plain set_pose."""
        return self.set_pose(name, T)

    def park(self, name: str) -> bool:
        """Move an unused model off the arena, one slot per name."""
        slot = list(self.entities).index(name)
        x, y, z = PARK_XYZ
        return self.set_pose(name, make_T((x + slot * PARK_STEP, y, z)))


class SimInterfacesScene(SimScene):
    """
    A simulator through sobits_sim_worlds' SceneClient (simulation_interfaces, its ADR 0002).

    Config per entity: name (its scene name in every simulator, default the task name; the client
    maps it per simulator, e.g. Isaac world models found under the world prim) and uri (registered:
    the body it moves, the model it spawns). path and body instead give explicit simulator ids
    (alias), as robots need.
    static {name: {pose: [x y z roll pitch yaw], bounds: [[min], [max]]}} answers for fixed
    entities; local_bounds (box in the entity frame) gives the world box of a movable entity from
    its live pose. Gazebo poses go through Gazebo's own /world/<world>/set_pose (the client's gz
    profile): gzserver's set_entity_state leaves a velocity command that makes the wheels slip.
    backend: the simulator (a SceneClient profile), 'auto' = the one running.
    pause_teleport: pause around robot teleports; None = as the simulator needs (its profile:
    Isaac, the only teleport that keeps the articulation intact).
    """

    def __init__(self, sn, entities: Dict[str, dict], backend: str = 'auto',
                 service_ns: Optional[str] = None, guard_prefixes: Sequence[str] = (),
                 teleport_only: Sequence[str] = (), static: Optional[Dict[str, dict]] = None,
                 pause_teleport: Optional[bool] = None, client=None) -> None:
        self.node = sn.node
        self.entities = entities
        self.guard = tuple(guard_prefixes)
        self.teleport_only = set(teleport_only)
        self.static = dict(static or {})
        self.pause_teleport = pause_teleport
        if client is None:
            from sobits_sim_worlds.sim_control.scene_client import SceneClient
            client = SceneClient(sn.node, backend, prefix=service_ns, callback_group=sn.cb,
                                 timeout_s=20.0)
        self.client = client
        self._aliased = set()

    def _check(self, path: str, teleport: bool = False) -> None:
        """Refuse articulation-internal prims (only the paused teleport paths are allowed)."""
        if any(path.startswith(g) for g in self.guard):
            if not (teleport and path in self.teleport_only):
                raise PermissionError('refusing simulator call on robot-internal prim ' + path)

    def _body(self, name: str) -> str:
        e = self.entities.get(name, {})
        return e.get('body', e.get('path', '/' + name))

    def _path(self, name: str) -> str:
        return self.entities.get(name, {}).get('path', '/' + name)

    def _id(self, name: str) -> str:
        """
        Return the client's name for an entity.

        Explicit ids aliased, else its scene name, uri registered.
        """
        e = self.entities.get(name, {})
        if 'path' in e:
            if name not in self._aliased:
                self.client.alias(name, self._path(name), self._body(name))
                self._aliased.add(name)
            return name
        sim = e.get('name', name)
        if sim not in self._aliased:
            if e.get('uri'):
                self.client.register(sim, e['uri'])
            self._aliased.add(sim)
        return sim

    def get_pose(self, name: str) -> Optional[np.ndarray]:
        if 'pose' in self.static.get(name, {}):
            x, y, z, r, p, yw = self.static[name]['pose']
            return make_T((x, y, z), rpy_to_mat(r, p, yw))
        self._check(self._body(name))
        pose = self.client.get_pose(self._id(name))
        if pose is None:
            return None
        return make_T(pose[:3], pose[3:])

    def get_twist(self, name: str):
        self._check(self._body(name))
        twist = self.client.get_twist(self._id(name))
        if twist is None:
            return None
        return np.array(twist[0]), np.array(twist[1])

    def get_bounds(self, name: str):
        if 'bounds' in self.static.get(name, {}):
            lo, hi = self.static[name]['bounds']
            return np.array(lo, dtype=float), np.array(hi, dtype=float)
        if 'local_bounds' in self.static.get(name, {}):
            T = self.get_pose(name)
            if T is None:
                return None
            lo, hi = (np.array(v, dtype=float) for v in self.static[name]['local_bounds'])
            corners = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1])
                                for z in (lo[2], hi[2])])
            w = corners @ T[:3, :3].T + T[:3, 3]
            return w.min(axis=0), w.max(axis=0)
        self._check(self._path(name))
        box = self.client.get_bounds(self._id(name))
        if box is None:
            return None
        return np.array(box[0]), np.array(box[1])

    def set_pose(self, name: str, T: np.ndarray, _teleport: bool = False) -> bool:
        self._check(self._body(name), _teleport)
        return self.client.set_pose(self._id(name), _pose(T))

    def set_playing(self, playing: bool) -> bool:
        return self.client.set_paused(not playing)

    def teleport_paused(self, name: str, T: np.ndarray) -> bool:
        """Pause, set the pose, play; the only teleport that keeps a robot articulation intact."""
        pause = self.pause_teleport
        if pause is None:
            pause = self.client.profile.pause_teleport
        if not pause:
            return self.set_pose(name, T, _teleport=True)
        if not self.set_playing(False):
            return False
        try:
            return self.set_pose(name, T, _teleport=True)
        finally:
            self.set_playing(True)

    def exists(self, name: str) -> bool:
        if name in self.static:
            return True
        return self.client.exists(self._id(name))

    def spawn(self, name: str, T: np.ndarray) -> bool:
        """Spawn from the configured uri; a taken name is teleported instead."""
        return self.client.spawn(self._id(name), self.entities[name]['uri'], _pose(T))


def _pose(T: np.ndarray) -> tuple:
    """4x4 -> (x, y, z, qx, qy, qz, qw)."""
    return tuple(float(v) for v in T[:3, 3]) + tuple(float(v) for v in mat_to_quat(T[:3, :3]))


BACKENDS = ('auto', 'isaac', 'gz', 'mujoco')   # SceneClient profiles; auto = the running one


def make_scene(sn, cfg: dict) -> SimScene:
    """Return the scene of cfg['backend'] (default auto: whichever simulator runs)."""
    backend = cfg.get('backend', 'auto')
    if backend not in BACKENDS:
        raise ValueError('unknown sim backend {!r}'.format(backend))
    return SimInterfacesScene(sn, cfg['entities'], backend, cfg.get('service_namespace'),
                              cfg.get('guard_prefixes', ()), cfg.get('teleport_only', ()),
                              cfg.get('static'), cfg.get('pause_teleport'))
