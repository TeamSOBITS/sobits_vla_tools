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
identifiers. One client serves Isaac Sim (isaacsim.ros2.sim_control), Gazebo (ros_gz_sim
gzserver) and MuJoCo (sobits_vla_common mujoco_sim_interfaces). What a simulator cannot answer
(Gazebo has no bounds service, MuJoCo no static-body poses) comes from sim.static.

Isaac: any state/bounds query of a prim inside a robot articulation makes Isaac re-parse
the robot and kills its ros2_control physics view, so such paths are refused (guard).
"""

from __future__ import annotations

import abc
import re
from typing import Dict, Optional, Sequence, Tuple

import numpy as np

from .ros_util import call_service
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
    A simulator over simulation_interfaces (global services).

    Config per entity: path (the model), body (the body that moves; defaults to path) and
    uri (only needed to spawn). static {name: {pose: [x y z roll pitch yaw], bounds:
    [[min], [max]]}} answers for fixed entities; local_bounds (box in the entity frame) gives the
    world box of a movable entity from its live pose. gz_set_pose (Gazebo's gz-transport
    /world/<world>/set_pose, called directly; any other non-empty value finds the running world):
    poses are set there instead, since gzserver's set_entity_state leaves a velocity command on
    the model that makes the wheels slip afterwards. pause_teleport: pause around robot teleports
    (Isaac: the only teleport that keeps the articulation intact).
    """

    def __init__(self, sn, entities: Dict[str, dict], service_ns: str = '',
                 guard_prefixes: Sequence[str] = (), teleport_only: Sequence[str] = (),
                 static: Optional[Dict[str, dict]] = None, pause_teleport: bool = True,
                 gz_set_pose: str = '') -> None:
        from simulation_interfaces.srv import (GetEntities, GetEntityBounds, GetEntityState,
                                               SetEntityState, SetSimulationState, SpawnEntity)
        self.node = sn.node
        self.entities = entities
        self.guard = tuple(guard_prefixes)
        self.teleport_only = set(teleport_only)
        self.static = dict(static or {})
        self.pause_teleport = pause_teleport
        ns = service_ns.rstrip('/')
        mk = self.node.create_client
        self._get = mk(GetEntityState, ns + '/get_entity_state', callback_group=sn.cb)
        self._set = mk(SetEntityState, ns + '/set_entity_state', callback_group=sn.cb)
        self._bounds = mk(GetEntityBounds, ns + '/get_entity_bounds', callback_group=sn.cb)
        self._spawn = mk(SpawnEntity, ns + '/spawn_entity', callback_group=sn.cb)
        self._list = mk(GetEntities, ns + '/get_entities', callback_group=sn.cb)
        self._sim_state = mk(SetSimulationState, ns + '/set_simulation_state',
                             callback_group=sn.cb)
        self._gz_pose = None    # world name of Gazebo's native set_pose ('' = the one running)
        if gz_set_pose:
            m = re.match(r'^/world/([^/]+)/set_pose$', gz_set_pose)
            self._gz_pose = m.group(1) if m else ''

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

    def _state(self, name: str):
        from simulation_interfaces.msg import Result
        from simulation_interfaces.srv import GetEntityState
        self._check(self._body(name))
        res = call_service(self.node, self._get, GetEntityState.Request(entity=self._body(name)),
                           5.0)
        if res is None or res.result.result != Result.RESULT_OK:
            return None
        return res.state

    def get_pose(self, name: str) -> Optional[np.ndarray]:
        if 'pose' in self.static.get(name, {}):
            x, y, z, r, p, yw = self.static[name]['pose']
            return make_T((x, y, z), rpy_to_mat(r, p, yw))
        st = self._state(name)
        if st is None:
            return None
        p, o = st.pose.position, st.pose.orientation
        return make_T((p.x, p.y, p.z), (o.x, o.y, o.z, o.w))

    def get_twist(self, name: str):
        st = self._state(name)
        if st is None:
            return None
        lin, ang = st.twist.linear, st.twist.angular
        return np.array([lin.x, lin.y, lin.z]), np.array([ang.x, ang.y, ang.z])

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
        from simulation_interfaces.msg import Bounds, Result
        from simulation_interfaces.srv import GetEntityBounds
        self._check(self._path(name))
        res = call_service(self.node, self._bounds,
                           GetEntityBounds.Request(entity=self._path(name)), 5.0)
        if (res is None or res.result.result != Result.RESULT_OK
                or res.bounds.type != Bounds.TYPE_BOX):
            return None
        a, b = res.bounds.points[0], res.bounds.points[1]
        return np.array([a.x, a.y, a.z]), np.array([b.x, b.y, b.z])

    def set_pose(self, name: str, T: np.ndarray, _teleport: bool = False) -> bool:
        from simulation_interfaces.msg import Result
        from simulation_interfaces.srv import SetEntityState
        self._check(self._body(name), _teleport)
        if self._gz_pose is not None:
            return self._set_pose_gz(self._body(name), T)
        req = SetEntityState.Request(entity=self._body(name))
        req.state.header.frame_id = 'world'
        p, o = req.state.pose.position, req.state.pose.orientation
        p.x, p.y, p.z = (float(v) for v in T[:3, 3])
        o.x, o.y, o.z, o.w = mat_to_quat(T[:3, :3])
        res = call_service(self.node, self._set, req, 5.0)
        if res is None or res.result.result != Result.RESULT_OK:
            msg = 'no response' if res is None else res.result.error_message
            self.node.get_logger().error('set_entity_state {}: {}'.format(req.entity, msg))
            return False
        return True

    def _set_pose_gz(self, entity: str, T: np.ndarray) -> bool:
        """Gazebo's own gz-transport /world/<world>/set_pose (no ROS bridge)."""
        from sobits_sim_worlds.sim_control import gz_native
        pose = tuple(float(v) for v in T[:3, 3]) + tuple(mat_to_quat(T[:3, :3]))
        try:
            ok = gz_native.set_pose(entity, pose, self._gz_pose or None, timeout_ms=5000)
        except RuntimeError as e:
            self.node.get_logger().error('gz set_pose {}: {}'.format(entity, e))
            return False
        if not ok:
            self.node.get_logger().error('gz set_pose {} failed'.format(entity))
        return ok

    def set_playing(self, playing: bool) -> bool:
        from simulation_interfaces.msg import Result, SimulationState
        from simulation_interfaces.srv import SetSimulationState
        st = SimulationState.STATE_PLAYING if playing else SimulationState.STATE_PAUSED
        res = call_service(self.node, self._sim_state,
                           SetSimulationState.Request(state=SimulationState(state=st)), 10.0)
        return res is not None and res.result.result == Result.RESULT_OK

    def teleport_paused(self, name: str, T: np.ndarray) -> bool:
        """Pause, set the pose, play; the only teleport that keeps a robot articulation intact."""
        if not self.pause_teleport:
            return self.set_pose(name, T, _teleport=True)
        if not self.set_playing(False):
            return False
        try:
            return self.set_pose(name, T, _teleport=True)
        finally:
            self.set_playing(True)

    def exists(self, name: str) -> bool:
        from simulation_interfaces.srv import GetEntities
        if name in self.static:
            return True
        res = call_service(self.node, self._list, GetEntities.Request(), 5.0)
        return res is not None and self._path(name) in res.entities

    def spawn(self, name: str, T: np.ndarray) -> bool:
        from simulation_interfaces.msg import Result, SpawnResult
        from simulation_interfaces.srv import SpawnEntity
        uri = self.entities[name]['uri']
        req = SpawnEntity.Request(name=self._path(name).lstrip('/'), allow_renaming=False,
                                  uri=uri)
        req.initial_pose.header.frame_id = 'world'
        p, o = req.initial_pose.pose.position, req.initial_pose.pose.orientation
        p.x, p.y, p.z = (float(v) for v in T[:3, 3])
        o.x, o.y, o.z, o.w = mat_to_quat(T[:3, :3])
        res = call_service(self.node, self._spawn, req, 20.0)
        if res is None:
            return False
        if res.result.result == SpawnResult.NAME_NOT_UNIQUE:
            return self.set_pose(name, T)
        if res.result.result != Result.RESULT_OK:
            self.node.get_logger().error('spawn {}: {}'.format(name, res.result.error_message))
            return False
        return True


IsaacSimScene = SimInterfacesScene        # name before the Gazebo / MuJoCo backends

# backend -> pause around robot teleports (gzserver and the MuJoCo adapter teleport while running)
BACKENDS = {'isaac': True, 'gz': False, 'mujoco': False, 'simulation_interfaces': True}


def make_scene(sn, cfg: dict) -> SimScene:
    """Build the backend named by cfg['backend'] (isaac | gz | mujoco | simulation_interfaces)."""
    backend = cfg.get('backend', 'isaac')
    if backend not in BACKENDS:
        raise ValueError('unknown sim backend {!r}'.format(backend))
    return SimInterfacesScene(sn, cfg['entities'], cfg.get('service_namespace', ''),
                              cfg.get('guard_prefixes', ()), cfg.get('teleport_only', ()),
                              cfg.get('static'), bool(cfg.get('pause_teleport',
                                                              BACKENDS[backend])),
                              cfg.get('gz_set_pose', ''))
