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

"""World collision objects, attach/detach and allowed-collision edits via move_group."""

from __future__ import annotations

import os
from typing import Dict, Iterable, List, Optional, Sequence

from geometry_msgs.msg import Point
from moveit_msgs.msg import (AllowedCollisionEntry, AllowedCollisionMatrix,
                             AttachedCollisionObject, CollisionObject, LinkPadding, PlanningScene,
                             PlanningSceneComponents, PlanningSceneWorld)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
import numpy as np
from shape_msgs.msg import Mesh, MeshTriangle, SolidPrimitive

from .ros_util import call_service
from .transforms import T_to_pose

_MESH_CACHE: Dict[tuple, tuple] = {}


def resolve_file(uri: str, model_roots: Optional[Sequence[str]] = None) -> str:
    """
    Return the local file of model://<model>/<file>, package://<pkg>/<file>, file:// or a path.

    model:// is looked up in sobits_sim_worlds' model roots (its models/, then
    GZ_SIM_RESOURCE_PATH), as Gazebo finds it; model_roots overrides them.
    """
    uri = uri.strip()
    if uri.startswith('file://'):
        return uri[len('file://'):]
    if uri.startswith('package://'):
        from ament_index_python.packages import get_package_share_directory
        pkg, _, rel = uri[len('package://'):].partition('/')
        return os.path.join(get_package_share_directory(pkg), rel)
    if uri.startswith('model://'):
        if model_roots is None:
            from sobits_sim_worlds.assets.sdf_models import model_roots as sim_model_roots
            model_roots = sim_model_roots()
        checked = [os.path.join(str(r), uri[len('model://'):].strip('/')) for r in model_roots]
        for path in checked:
            if os.path.isfile(path):
                return path
        raise FileNotFoundError('{} not found, checked: {}'.format(uri, ', '.join(checked)))
    return os.path.expanduser(uri)


def load_mesh(path: str, scale: float = 1.0, local_T: Optional[np.ndarray] = None) -> tuple:
    """(vertices Nx3, faces Mx3) of a mesh file or uri, scaled then moved by local_T (cached)."""
    key = (path, float(scale), None if local_T is None else local_T.tobytes())
    if key not in _MESH_CACHE:
        import trimesh
        m = trimesh.load(resolve_file(path), force='mesh')
        v = np.asarray(m.vertices, dtype=float) * scale
        if local_T is not None:
            v = v @ local_T[:3, :3].T + local_T[:3, 3]
        _MESH_CACHE[key] = (v, np.asarray(m.faces, dtype=int))
    return _MESH_CACHE[key]


def mesh_msg(vertices: np.ndarray, faces: np.ndarray) -> Mesh:
    msg = Mesh()
    msg.vertices = [Point(x=float(a), y=float(b), z=float(c)) for a, b, c in vertices]
    msg.triangles = [MeshTriangle(vertex_indices=[int(i) for i in f]) for f in faces]
    return msg


class PlanningSceneClient:
    """Synchronous edits through /apply_planning_scene; all poses are 4x4 in the frame."""

    def __init__(self, sn, namespace: str, frame: str) -> None:
        self.node = sn.node
        self.frame = frame
        ns = namespace.rstrip('/')
        self._apply = self.node.create_client(
            ApplyPlanningScene, ns + '/apply_planning_scene', callback_group=sn.cb)
        self._get = self.node.create_client(
            GetPlanningScene, ns + '/get_planning_scene', callback_group=sn.cb)
        self.objects: List[str] = []
        self.attached: Dict[str, str] = {}

    def apply(self, scene: PlanningScene) -> bool:
        scene.is_diff = True
        scene.robot_state.is_diff = True
        res = call_service(self.node, self._apply, ApplyPlanningScene.Request(scene=scene), 10.0)
        return bool(res and res.success)

    def _add(self, obj: CollisionObject) -> bool:
        obj.header.frame_id = self.frame
        obj.operation = CollisionObject.ADD
        if obj.id not in self.objects:
            self.objects.append(obj.id)
        return self.apply(PlanningScene(world=PlanningSceneWorld(collision_objects=[obj])))

    def add_box(self, oid: str, size: Sequence[float], T: np.ndarray) -> bool:
        o = CollisionObject(id=oid, pose=T_to_pose(T))
        o.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(map(float, size)))]
        o.primitive_poses = [T_to_pose(np.eye(4))]
        return self._add(o)

    def add_cylinder(self, oid: str, height: float, radius: float, T: np.ndarray) -> bool:
        """Cylinder along local z, centred on T."""
        o = CollisionObject(id=oid, pose=T_to_pose(T))
        o.primitives = [SolidPrimitive(type=SolidPrimitive.CYLINDER,
                                       dimensions=[float(height), float(radius)])]
        o.primitive_poses = [T_to_pose(np.eye(4))]
        return self._add(o)

    def add_mesh(self, oid: str, path: str, T: np.ndarray, scale: float = 1.0,
                 local_T: Optional[np.ndarray] = None) -> bool:
        """Mesh file or uri (resolve_file); scale and local_T (mesh -> object frame) baked in."""
        v, f = load_mesh(path, scale, local_T)
        o = CollisionObject(id=oid, pose=T_to_pose(T))
        o.meshes = [mesh_msg(v, f)]
        o.mesh_poses = [T_to_pose(np.eye(4))]
        return self._add(o)

    def add_boxes(self, oid: str, boxes: Iterable[tuple], T: np.ndarray) -> bool:
        """One object from several (size, local 4x4) boxes."""
        o = CollisionObject(id=oid, pose=T_to_pose(T))
        for size, lt in boxes:
            o.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX,
                                               dimensions=list(map(float, size))))
            o.primitive_poses.append(T_to_pose(lt))
        return self._add(o)

    def attached_ids(self) -> set:
        """Ids of objects move_group currently has attached to the robot."""
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
        res = call_service(self.node, self._get, req, 5.0)
        if res is None:
            return set(self.attached)
        return {a.object.id for a in res.scene.robot_state.attached_collision_objects}

    def remove(self, ids: Iterable[str]) -> bool:
        scene = PlanningScene()
        attached = self.attached_ids()
        for oid in ids:
            self.attached.pop(oid, None)
            if oid in attached:
                scene.robot_state.attached_collision_objects.append(AttachedCollisionObject(
                    object=CollisionObject(id=oid, operation=CollisionObject.REMOVE)))
            scene.world.collision_objects.append(
                CollisionObject(id=oid, operation=CollisionObject.REMOVE))
            if oid in self.objects:
                self.objects.remove(oid)
        return self.apply(scene)

    def clear(self, extra: Sequence[str] = ()) -> bool:
        """Remove every object this client added plus extra ids (attached or not)."""
        return self.remove(list(dict.fromkeys(list(self.objects) + list(extra))))

    def attach(self, oid: str, link: str, touch_links: Sequence[str]) -> bool:
        """Move an existing world object onto the link."""
        aco = AttachedCollisionObject(link_name=link, touch_links=list(touch_links))
        aco.object = CollisionObject(id=oid, operation=CollisionObject.ADD)
        aco.object.header.frame_id = link
        scene = PlanningScene()
        scene.robot_state.attached_collision_objects = [aco]
        ok = self.apply(scene)
        if ok:
            self.attached[oid] = link
        return ok

    def detach(self, oid: str, link: str) -> bool:
        """Back into the world at its current pose; a no-op when not attached."""
        if self.attached.pop(oid, None) is None:
            return True
        aco = AttachedCollisionObject(link_name=link)
        aco.object = CollisionObject(id=oid, operation=CollisionObject.REMOVE)
        scene = PlanningScene()
        scene.robot_state.attached_collision_objects = [aco]
        return self.apply(scene)

    def set_link_padding(self, paddings: Dict[str, float]) -> bool:
        """Set robot link paddings (planning margin, scene state that persists in move_group)."""
        scene = PlanningScene()
        scene.link_padding = [LinkPadding(link_name=n, padding=float(p))
                              for n, p in paddings.items()]
        return self.apply(scene)

    def get_acm(self) -> Optional[AllowedCollisionMatrix]:
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        res = call_service(self.node, self._get, req, 5.0)
        return None if res is None else res.scene.allowed_collision_matrix

    def set_allowed(self, names_a: Sequence[str], names_b: Sequence[str],
                    allowed: bool = True) -> bool:
        """Allow (or forbid) every pair a x b; the full matrix is resent."""
        acm = self.get_acm()
        if acm is None:
            return False
        names = list(acm.entry_names)
        rows = [list(e.enabled) for e in acm.entry_values]
        for n in list(names_a) + list(names_b):
            if n not in names:
                names.append(n)
                for r in rows:
                    r.append(False)
                rows.append([False] * len(names))
        idx = {n: i for i, n in enumerate(names)}
        for a in names_a:
            for b in names_b:
                if a != b:
                    rows[idx[a]][idx[b]] = allowed
                    rows[idx[b]][idx[a]] = allowed
        acm.entry_names = names
        acm.entry_values = [AllowedCollisionEntry(enabled=r) for r in rows]
        return self.apply(PlanningScene(allowed_collision_matrix=acm))
