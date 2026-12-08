#!/usr/bin/env python3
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

# Robot side of the reset; the scene comes from sobits_sim_worlds (ADR 0003).

"""
World reset node: the single owner of scene-reset logic for both deploy and collection.

Loads the scene file named by world_reset.scene (sobits_sim_worlds config/tasks, or <package>/<name> for a package's config/tasks; ADR 0003) and places every
model of a preset -- position and orientation -- through sobits_sim_worlds' SceneResetter (SceneClient,
simulation_interfaces, ADR 0002): spawn-or-teleport, and remove = delete (Gazebo) or park
(Isaac Sim, MuJoCo). Teleports run only when use_sim_time is true. The robot re-pose is published straight
to the joint controllers from the same scene YAML, so no teleop node is required.
Advertises ~/reset_world (VlaResetWorld). Blocking work runs on a
ReentrantCallbackGroup under a MultiThreadedExecutor so the reset never deadlocks
the executor.

Parameters:

  world_reset.scene            str     task name (sobits_sim_worlds config/tasks/<name>.yaml), <package>/<name>, or path
  world_reset.backend          str     simulator: 'gz' (default; needs ros_gz_sim gzserver,
                                       sim_minimal simulator:=gz), 'isaac' (urdf2usd_ros
                                       runner) or 'mujoco' (sim_minimal sim_server:=true)
  world_reset.asset_root       str     isaac: dir holding usd/ ('' = SOBITS_SIM_ASSET_ROOT
                                       or sobits_sim_worlds export/)
  world_reset.settle_s         float
  world_reset.active_preset    str     preset used when a call sends "" ('' = the scene's)
  world_reset.reset_pose.wait                     bool      wait for the arm to
                                                            settle before the
                                                            teleports
  world_reset.reset_pose.wait_s                   float     that wait's timeout
  world_reset.reset_pose.groups                   str[]     joint groups to pose
  world_reset.reset_pose.<group>.topic            str       JointTrajectory topic
  world_reset.reset_pose.<group>.joints           str[]     joint names
  world_reset.reset_pose.<group>.positions        float[]   targets, same order
"""

from __future__ import annotations

import math
from threading import Lock
import time
from typing import Any, Dict, Optional

from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import JointState
from sobits_interfaces.srv import VlaResetWorld
from sobits_vla_common.param_schema import declare_from_schema, P, read_schema
from sobits_sim_worlds.randomization.scene_reset import ResetResult, SceneResetter
from sobits_sim_worlds.scene import spec as scene_spec
from sobits_sim_worlds.sim_control import profiles as sim_profiles
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


# Fixed-name params only. reset_pose groups are keyed by a list param resolved
# at runtime (Template can't nest a dynamic key inside another dynamic key).
_SCHEMA = {
    'world_reset': {
        # Task file: a name in sobits_sim_worlds config/tasks/, <package>/<name> (e.g. sobits_vla_common/...) or a path.
        'scene': P(''),
        'backend': P('gz'),
        'asset_root': P(''),
        'settle_s': P(0.5),
        # Preset applied when a caller sends preset:"" -- which every caller
        # does unless it sets the field. '' = the scene file's active_preset.
        'active_preset': P(''),
        # Redraw budget when a randomized pose lands inside another model's
        # radius. Exceeding it accepts an overlap rather than skipping a reset.
        'max_placement_tries': P(100),
        # Robot re-pose is published straight to the joint controllers from
        # this node's own scene YAML -- no dependency on a teleop node.
        'reset_pose': {
            'groups': P(['']),
            'time_from_start': P(3.0),
            # Trajectories are fire-and-forget, so wait out the motion before
            # teleporting onto a still-moving base.
            'wait_s': P(4.0),
            # False skips waiting for the arm to settle before teleporting --
            # faster, but a still-moving base gets shoved by arm reaction torque.
            'wait': P(True),
        },
        # Swerve steering is not part of the reset pose and keeps the last episode's
        # angle; a tiny forward cmd_vel turns the wheels straight. Empty topic disables.
        'straighten_wheels': {
            'cmd_vel_topic': P(''),
            'joints': P(['']),
            'wait_s': P(4.0),
            'tol_rad': P(0.05),
        },
        # Absolute: this node runs un-namespaced, so a relative name would
        # resolve to /joint_states where the robot publishes nothing.
        'joint_states_topic': P('/sobit_home/joint_states'),
        'still_eps_rad': P(0.002),
        'still_hold_s': P(0.4),
        # Max joint error to the reset pose before teleporting [rad / m].
        'target_tol': P(0.05),
    },
}


class WorldResetNode(Node):

    def __init__(self) -> None:
        super().__init__('world_reset_node')
        self._cb_group = ReentrantCallbackGroup()

        declare_from_schema(self, _SCHEMA)
        params = read_schema(self, _SCHEMA).world_reset

        self._settle_s = float(params.settle_s)
        self._pose_time_from_start = float(params.reset_pose.time_from_start)
        self._pose_wait_s = float(params.reset_pose.wait_s)
        self._pose_wait = bool(params.reset_pose.wait)
        self._joint_states_topic = str(params.joint_states_topic)
        self._still_eps = float(params.still_eps_rad)
        self._still_hold_s = float(params.still_hold_s)
        self._target_tol = float(params.target_tol)
        self._max_placement_tries = int(params.max_placement_tries)
        self._joint_lock = Lock()
        self._reset_lock = Lock()
        self._last_joint_positions: Optional[Dict[str, float]] = None
        if not str(params.scene):
            raise RuntimeError(
                'world_reset.scene is unset -- pass a world_reset config to this node '
                '(see sobits_vla_common/config/world_reset_<robot>.yaml).'
            )
        self._scene = scene_spec.load(str(params.scene))
        if params.active_preset:
            self._scene.active_preset = str(params.active_preset)
        if not self._scene.presets:
            raise RuntimeError('Scene {} has no presets.'.format(self._scene.path))
        self._backend = str(params.backend)
        if self._backend not in sim_profiles.PROFILES:
            raise RuntimeError('world_reset.backend must be one of {}, got {!r}'.format(
                sorted(sim_profiles.PROFILES), self._backend))

        # rclpy declares use_sim_time on every node; the launcher sets it.
        self._sim_enabled = bool(self.get_parameter('use_sim_time').value)

        self._resetter = SceneResetter(
            self, self._backend, self._scene, asset_root=str(params.asset_root) or None,
            callback_group=self._cb_group, max_placement_tries=self._max_placement_tries,
        )

        self._pose_groups = self._load_reset_pose(params)
        self._init_straighten_wheels(params.straighten_wheels)
        if self._pose_groups:
            self.create_subscription(
                JointState,
                self._joint_states_topic,
                self._on_joint_states,
                QoSProfile(depth=10),
                callback_group=self._cb_group,
            )

        self._reset_srv = self.create_service(
            VlaResetWorld,
            '~/reset_world',
            self._on_reset_world,
            callback_group=self._cb_group,
        )

        self.get_logger().info(
            'World reset node ready: backend={}, scene={}, world={!r}, sim_enabled={}, presets={}, '
            'reset_pose_groups={}.'.format(
                self._backend, self._scene.path.stem, self._scene.world, self._sim_enabled,
                sorted(self._scene.presets),
                [g['name'] for g in self._pose_groups] or '<none>',
            )
        )

    def _load_reset_pose(self, params: Any) -> list:
        """Read the reset_pose block: one trajectory publisher per joint group."""
        groups = []
        for name in params.reset_pose.groups:
            # '' is the schema default: no robot to pose.
            if not name:
                continue
            base = 'world_reset.reset_pose.{}'.format(name)
            self.declare_parameter(base + '.topic', '')
            self._declare_array(base + '.joints')
            self._declare_array(base + '.positions')
            topic = str(self.get_parameter(base + '.topic').value)
            joints = list(self.get_parameter(base + '.joints').value or [])
            positions = [
                float(p) for p in (self.get_parameter(base + '.positions').value or [])
            ]
            if not topic or not joints:
                self.get_logger().error(
                    'reset_pose group {!r}: topic or joints missing -- '
                    'skipping.'.format(name)
                )
                continue
            if len(joints) != len(positions):
                self.get_logger().error(
                    'reset_pose group {!r}: {} joints but {} positions -- '
                    'skipping.'.format(name, len(joints), len(positions))
                )
                continue
            groups.append({
                'name': name,
                'joints': joints,
                'positions': positions,
                'pub': self.create_publisher(JointTrajectory, topic, 10),
            })
        return groups

    def _send_reset_pose(self) -> bool:
        """
        Publish the reset pose to the joint controllers; blocking until still.

        Self-contained: the trajectories come from this node's scene YAML, so
        no teleop node needs to be running. True when nothing is configured.
        """
        if not self._pose_groups:
            return True

        # One re-send: a stray controller command can preempt the first trajectory.
        for attempt in range(2):
            self._publish_reset_pose()
            if self._wait_until_still():
                return True
        return False

    def _publish_reset_pose(self) -> None:
        stamp = rclpy.time.Time().to_msg()
        for group in self._pose_groups:
            traj = JointTrajectory()
            traj.header.stamp = stamp
            traj.joint_names = group['joints']
            point = JointTrajectoryPoint()
            point.positions = group['positions']
            point.velocities = [0.0] * len(group['positions'])
            point.time_from_start = Duration(
                sec=int(self._pose_time_from_start),
                nanosec=int(
                    (self._pose_time_from_start % 1.0) * 1e9
                ),
            )
            traj.points.append(point)
            group['pub'].publish(traj)
        self.get_logger().info(
            'Reset pose sent over {} joint group(s), {:.1f}s.'.format(
                len(self._pose_groups), self._pose_time_from_start
            )
        )

    def _init_straighten_wheels(self, sw) -> None:
        self._wheel_joints = [j for j in sw.joints if j]
        self._wheel_wait_s = float(sw.wait_s)
        self._wheel_tol = float(sw.tol_rad)
        self._cmd_vel_pub = (
            self.create_publisher(Twist, sw.cmd_vel_topic, 10)
            if sw.cmd_vel_topic and self._wheel_joints else None
        )

    def _straighten_wheels(self) -> bool:
        """
        Turn the swerve wheels straight before the teleport.

        The swerve controller re-publishes its own steering goal every cycle,
        so a direct steer command is overwritten; a 1e-4 m/s forward cmd_vel
        (translational mode) sets that goal to straight instead. Straight
        means 0 or pi: the controller may flip a wheel and drive it reversed.
        """
        if self._cmd_vel_pub is None:
            return True
        creep, stop = Twist(), Twist()
        creep.linear.x = 1e-4
        deadline = time.monotonic() + self._wheel_wait_s
        ok = False
        while time.monotonic() < deadline:
            self._cmd_vel_pub.publish(creep)
            time.sleep(0.1)
            with self._joint_lock:
                cur = dict(self._last_joint_positions or {})
            angles = [cur[j] for j in self._wheel_joints if j in cur]
            if len(angles) == len(self._wheel_joints) and wheels_straight(angles, self._wheel_tol):
                ok = True
                break
        for _ in range(3):
            self._cmd_vel_pub.publish(stop)
            time.sleep(0.05)
        if not ok:
            self.get_logger().warning(
                'Wheels not straight after {:.1f}s.'.format(self._wheel_wait_s)
            )
        return ok

    def _on_joint_states(self, msg: JointState) -> None:
        # Keyed by name: several controllers publish this topic with the same
        # joints in different orders, so index-wise comparison is meaningless.
        with self._joint_lock:
            self._last_joint_positions = dict(zip(msg.name, msg.position))

    def _wait_until_still(self) -> bool:
        """
        Block until the arm stops moving, so the teleport lands on a still base.

        The pose service returns as soon as the trajectory is published, and a
        fixed sleep either wastes time or fires mid-motion. Poll joint_states
        and return once every joint has held position across two samples.

        Skipped entirely when reset_pose.wait is False (or the timeout is
        non-positive), so the reset proceeds without settling the arm.
        """
        if not self._pose_wait or self._pose_wait_s <= 0.0:
            return True
        deadline = time.monotonic() + self._pose_wait_s
        target = {j: p for g in self._pose_groups for j, p in zip(g['joints'], g['positions'])}
        prev = None
        still_since = None
        while time.monotonic() < deadline:
            time.sleep(0.1)
            with self._joint_lock:
                cur = dict(self._last_joint_positions or {})
            if not cur:
                continue
            shared = cur.keys() & prev.keys() if prev else set()
            # Still alone passes before the trajectory starts, or after a stray
            # command preempts it: also require the pose to be reached.
            at_target = all(
                abs(cur[j] - p) < self._target_tol for j, p in target.items() if j in cur
            )
            if shared and at_target:
                moved = max(abs(cur[j] - prev[j]) for j in shared)
                if moved < self._still_eps:
                    if still_since is None:
                        still_since = time.monotonic()
                    elif time.monotonic() - still_since >= self._still_hold_s:
                        return True
                else:
                    still_since = None
            prev = cur
        self.get_logger().warning(
            'Robot not at the reset pose after {:.1f}s.'.format(self._pose_wait_s)
        )
        return False

    def _declare_array(self, name: str) -> None:
        """Declare an array param that may be absent; [] alone carries no type."""
        self.declare_parameter(
            name, None, ParameterDescriptor(dynamic_typing=True)
        )

    def _on_reset_world(
        self,
        request: VlaResetWorld.Request,
        response: VlaResetWorld.Response,
    ) -> VlaResetWorld.Response:
        # One reset at a time: concurrent callers would interleave set_pose
        # calls and each would see the other's teleports as failures.
        with self._reset_lock:
            return self._reset_once(request, response)

    def _reset_once(
        self,
        request: VlaResetWorld.Request,
        response: VlaResetWorld.Response,
    ) -> VlaResetWorld.Response:
        # Pose BEFORE the teleports: arm reaction torque shoves the brake-less
        # mobile base, so posing afterwards would push it off the target.
        pose_ok = self._send_reset_pose()
        pose_ok = self._straighten_wheels() and pose_ok

        if self._sim_enabled:
            result = self._resetter.reset(preset=request.preset)
            # Empty request defers to the scene's active_preset; log the one
            # actually applied, not a misleading 'default' literal.
            effective = self._resetter.effective_preset(request.preset)
            self.get_logger().info(
                'World reset (preset={!r}): {}'.format(effective, result.message)
            )
        else:
            result = ResetResult(True, 'Sim disabled -- no teleports.')

        if self._settle_s > 0.0:
            time.sleep(self._settle_s)

        response.success = result.success and pose_ok
        response.models_reset = result.models_reset
        response.message = result.message
        if not pose_ok:
            response.message += ' Reset pose failed.'
        return response


def wheels_straight(angles, tol: float) -> bool:
    """Return True when every steer angle is within tol of 0 or +-pi (flipped = straight)."""
    return all(abs((a + math.pi / 2) % math.pi - math.pi / 2) < tol for a in angles)


def main(args: Optional[Any] = None) -> None:
    rclpy.init(args=args)
    node = WorldResetNode()
    # A reset callback blocks for seconds; the spare threads keep joint_states
    # and the pose-service reply flowing while it does.
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
