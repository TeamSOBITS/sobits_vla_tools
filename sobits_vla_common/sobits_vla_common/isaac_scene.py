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
Isaac Sim scene backend over simulation_interfaces (deploy_node's logger poses).

Isaac Sim 6.1 (isaacsim.ros2.sim_control) names an entity by its prim path
"/<name>". model://<m> resolves to <asset_root>/usd/models/<m>/<m>.usda, the
layout scripts/export_sim_formats.py writes. Removal parks the model instead of
deleting it: deleting a physics prim while playing invalidates the tensor views
that ros2_control and sensors hold.
"""

from __future__ import annotations

import os
import re
from threading import Event, Lock
from typing import Callable, Dict, Optional

from geometry_msgs.msg import PoseStamped

# gz-usd puts PhysicsRigidBodyAPI on the link prim, one level under the model.
_RIGID_RE = re.compile(
    r'def Xform "([^"]+)"\s*\(\s*(?:prepend )?apiSchemas = \[[^\]]*"PhysicsRigidBodyAPI"'
)
# Off the arena on the single Isaac floor plane; one slot per model.
PARK_X, PARK_Y, PARK_Z, PARK_STEP = 20.0, 20.0, 0.05, 0.3


def default_asset_root() -> str:
    """$SOBITS_SIM_ASSET_ROOT, else sobits_sim_worlds' source export/ (not installed)."""
    root = os.environ.get('SOBITS_SIM_ASSET_ROOT', '')
    if root:
        return os.path.abspath(os.path.expanduser(root))
    from ament_index_python.packages import get_package_share_directory
    # symlink-install links package.xml back to the source package
    pkg_xml = os.path.join(get_package_share_directory('sobits_sim_worlds'), 'package.xml')
    return os.path.join(os.path.dirname(os.path.realpath(pkg_xml)), 'export')


def resolve_uri(uri: str, asset_root: str) -> str:
    """model://<m> -> <asset_root>/usd/models/<m>/<m>.usda; anything else unchanged."""
    if not uri.startswith('model://'):
        return uri
    name = uri[len('model://'):].strip('/')
    return os.path.join(asset_root, 'usd', 'models', name, name + '.usda')


def rigid_body_child(usd_path: str) -> Optional[str]:
    """Name of the first rigid-body prim in an ASCII USD file; None if static or unreadable."""
    try:
        with open(usd_path) as f:
            match = _RIGID_RE.search(f.read())
    except OSError:
        return None
    return match.group(1) if match else None


class IsaacScene:
    """Spawn / teleport / park entities through Isaac's simulation_interfaces services."""

    def __init__(
        self, node, callback_group, asset_root: str, uris: Dict[str, str],
        wait_future: Callable,
    ) -> None:
        from simulation_interfaces.srv import SetEntityState, SpawnEntity

        self._node = node
        self._asset_root = asset_root
        self._uris = uris
        self._wait = wait_future
        self._spawn = node.create_client(
            SpawnEntity, '/spawn_entity', callback_group=callback_group)
        self._set_state = node.create_client(
            SetEntityState, '/set_entity_state', callback_group=callback_group)
        # Robots move through the host runner's articulation teleport: /set_entity_state on /<robot>
        # rewrites only the Xform, so the base keeps the offset it drove and PhysX can diverge after a turn.
        self._set_robot = node.create_client(
            SetEntityState, '/isaac_sim/set_robot_state', callback_group=callback_group)
        self._warned_robot = False
        # Model name -> prim path PhysX moves (rigid child, or the model root when static).
        self._body_path: Dict[str, str] = {}
        for name, uri in uris.items():
            child = rigid_body_child(resolve_uri(uri, asset_root))
            self._body_path[name] = '/{}/{}'.format(name, child) if child else '/' + name
        self._park_slot: Dict[str, int] = {}

    def _call(self, client, req, timeout_s: float):
        if not client.wait_for_service(timeout_sec=2.0):
            self._node.get_logger().error('{} unavailable.'.format(client.srv_name))
            return None
        fut = client.call_async(req)
        if not self._wait(fut, timeout_s):
            self._node.get_logger().error('{} timed out.'.format(client.srv_name))
            return None
        return fut.result()

    @staticmethod
    def _pose(x, y, z, qx, qy, qz, qw) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = 'world'
        p, o = pose.pose.position, pose.pose.orientation
        p.x, p.y, p.z = float(x), float(y), float(z)
        o.x, o.y, o.z, o.w = float(qx), float(qy), float(qz), float(qw)
        return pose

    def spawn(self, name: str, uri: str, x, y, z, qx, qy, qz, qw) -> bool:
        """Spawn the model; True also when it already exists (it is then teleported)."""
        from simulation_interfaces.msg import Result, SpawnResult
        from simulation_interfaces.srv import SpawnEntity

        path = resolve_uri(uri, self._asset_root)
        req = SpawnEntity.Request(name=name, allow_renaming=False, uri=path)
        req.initial_pose = self._pose(x, y, z, qx, qy, qz, qw)
        res = self._call(self._spawn, req, 15.0)
        if res is None:
            return False
        if res.result.result == Result.RESULT_OK:
            return True
        if res.result.result == SpawnResult.NAME_NOT_UNIQUE:
            return self.set_pose(name, x, y, z, qx, qy, qz, qw)
        self._node.get_logger().error('spawn {!r}: {}'.format(name, res.result.error_message))
        return False

    def set_pose(self, name: str, x, y, z, qx, qy, qz, qw, missing_ok: bool = False) -> bool:
        """Teleport with zero velocity; robots and other uri-less entities use /<name>."""
        from simulation_interfaces.msg import Result
        from simulation_interfaces.srv import SetEntityState

        req = SetEntityState.Request(entity=self._body_path.get(name, '/' + name))
        req.state.header.frame_id = 'world'
        req.state.pose = self._pose(x, y, z, qx, qy, qz, qw).pose
        client = self._set_state
        if name not in self._uris:
            if self._set_robot.wait_for_service(timeout_sec=1.0):
                client = self._set_robot
            elif not self._warned_robot:
                self._warned_robot = True
                self._node.get_logger().warning(
                    '/isaac_sim/set_robot_state unavailable (old runner): teleporting {!r} through '
                    '/set_entity_state, which leaves the base where it drove.'.format(name))
        res = self._call(client, req, 5.0)
        if res is None:
            return False
        if missing_ok and res.result.result == Result.RESULT_NOT_FOUND:
            return True
        if res.result.result != Result.RESULT_OK:
            self._node.get_logger().error('set_entity_state {!r}: {}'.format(
                req.entity, res.result.error_message))
            return False
        return True

    def park(self, name: str) -> bool:
        """Move an unused model to its own slot off the arena; a no-op if never spawned."""
        slot = self._park_slot.setdefault(name, len(self._park_slot))
        return self.set_pose(name, PARK_X + slot * PARK_STEP, PARK_Y, PARK_Z,
                             0.0, 0.0, 0.0, 1.0, missing_ok=True)


class IsaacPoseReader:
    """
    World poses for the episode logger, as gz_utils.gz_get_pose returns them.

    Objects are read over service (/get_entity_state by prim path; MuJoCo: the server's, by entity
    name). The robot comes from its ground-truth odometry topic: a state query inside the
    articulation kills the ros2_control view (Isaac).
    """

    def __init__(self, node, callback_group, paths: Dict[str, str],
                 odom_topics: Dict[str, str], timeout_s: float = 1.5,
                 service: str = '/get_entity_state') -> None:
        from nav_msgs.msg import Odometry
        from simulation_interfaces.srv import GetEntityState

        self._node = node
        self._paths = dict(paths)
        self._timeout_s = timeout_s
        self._get_state = node.create_client(
            GetEntityState, service, callback_group=callback_group)
        self._lock = Lock()
        self._odom: Dict[str, Dict[str, float]] = {}
        self._subs = [
            node.create_subscription(
                Odometry, topic, lambda msg, n=name: self._on_odom(n, msg), 5,
                callback_group=callback_group)
            for name, topic in odom_topics.items()
        ]

    @staticmethod
    def _as_dict(position, orientation) -> Dict[str, float]:
        from sobits_vla_common.gz_utils import quat_to_rpy
        roll, pitch, yaw = quat_to_rpy(
            orientation.x, orientation.y, orientation.z, orientation.w)
        return {'x': position.x, 'y': position.y, 'z': position.z,
                'roll': roll, 'pitch': pitch, 'yaw': yaw}

    def _on_odom(self, name: str, msg) -> None:
        pose = self._as_dict(msg.pose.pose.position, msg.pose.pose.orientation)
        with self._lock:
            self._odom[name] = pose

    def __call__(self, name: str) -> Optional[Dict[str, float]]:
        """Pose of a configured model, None when unknown or the simulator does not answer."""
        from simulation_interfaces.msg import Result
        from simulation_interfaces.srv import GetEntityState

        with self._lock:
            if name in self._odom:
                return dict(self._odom[name])
        path = self._paths.get(name)
        if not path or not self._get_state.service_is_ready():
            return None
        done = Event()
        future = self._get_state.call_async(GetEntityState.Request(entity=path))
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout=self._timeout_s):
            return None
        res = future.result()
        if res is None or res.result.result != Result.RESULT_OK:
            return None
        return self._as_dict(res.state.pose.position, res.state.pose.orientation)
