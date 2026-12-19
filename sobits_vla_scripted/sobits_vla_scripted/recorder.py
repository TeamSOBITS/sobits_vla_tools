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
Recording hooks for scripted episodes.

RecorderClient drives sobits_vla_rosbag_collection through its own interface (task
update service, VlaCommand RECORD / SAVE / DELETE, status feed). CommandMirror republishes
each controller's tracked setpoint (controller_state.reference) as a one-point
JointTrajectory on a mirror topic: the converter reads joint actions from JointTrajectory
command topics, which only teleop publishes; the scripted runner commands the controllers
through FollowJointTrajectory actions instead.
"""

from __future__ import annotations

import threading
import time
from typing import Dict, Optional

from control_msgs.msg import JointTrajectoryControllerState
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sobits_interfaces.msg import VlaStatus
from sobits_interfaces.srv import VlaCommand, VlaUpdateTask
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .ros_util import call_service


class CommandMirror:
    """Republish controller_state.reference on <ns>/<prefix>/<controller>/joint_trajectory."""

    def __init__(self, sn, namespace: str, controllers, prefix: str = 'scripted_cmd',
                 rate_hz: float = 30.0) -> None:
        self.period = 1.0 / rate_hz if rate_hz > 0 else 0.0
        self._last: Dict[str, float] = {}
        self.counts: Dict[str, int] = {}
        ns = namespace.rstrip('/')
        self._pubs = {}
        for c in controllers:
            self._pubs[c] = sn.node.create_publisher(
                JointTrajectory, '{}/{}/{}/joint_trajectory'.format(ns, prefix, c), 10)
            sn.node.create_subscription(
                JointTrajectoryControllerState, '{}/{}/controller_state'.format(ns, c),
                lambda m, c=c: self._on_state(c, m), 10, callback_group=sn.cb)

    def _on_state(self, controller: str, msg: JointTrajectoryControllerState) -> None:
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t - self._last.get(controller, -1e9) < self.period:
            return
        self._last[controller] = t
        out = JointTrajectory()
        out.header.stamp = msg.header.stamp
        out.joint_names = list(msg.joint_names)
        out.points = [JointTrajectoryPoint(positions=list(msg.reference.positions))]
        self._pubs[controller].publish(out)
        self.counts[controller] = self.counts.get(controller, 0) + 1


class RecorderClient:
    """Task / RECORD / SAVE / DELETE through the collection node; status kept from its feed."""

    def __init__(self, sn, node_path: str) -> None:
        self.sn = sn
        n = sn.node
        self._cmd = n.create_client(VlaCommand, node_path + '/command', callback_group=sn.cb)
        self._task = n.create_client(VlaUpdateTask, node_path + '/vla_task_update',
                                     callback_group=sn.cb)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.status: Optional[VlaStatus] = None
        self.status_wall = 0.0                          # wall time of the last status message
        self.last_event: Optional[VlaStatus] = None     # latest message carrying an event
        self._lock = threading.Lock()
        n.create_subscription(VlaStatus, node_path + '/status', self._on_status, latched,
                              callback_group=sn.cb)

    def _on_status(self, msg: VlaStatus) -> None:
        with self._lock:
            self.status = msg
            self.status_wall = time.monotonic()
            if msg.event != VlaStatus.EVENT_NONE:
                self.last_event = msg

    def wait_ready(self, timeout_s: float = 20.0) -> bool:
        return (self._cmd.wait_for_service(timeout_sec=timeout_s)
                and self._task.wait_for_service(timeout_sec=timeout_s))

    def set_task(self, label: str) -> bool:
        res = call_service(self.sn.node, self._task, VlaUpdateTask.Request(label=label), 10.0)
        # the node refuses the label it already has (a later run on the same node):
        # that task is set
        return bool(res and (res.success or 'already the current task' in res.message))

    def command(self, cmd: int) -> tuple:
        res = call_service(self.sn.node, self._cmd, VlaCommand.Request(command=cmd), 30.0)
        return (bool(res and res.success), res.message if res else 'no response')

    def alive(self, max_age_s: float = 5.0) -> bool:
        """Status feed (1 Hz heartbeat) seen recently and the command service available."""
        return (time.monotonic() - self.status_wall < max_age_s
                and self._cmd.service_is_ready())

    def recording(self) -> bool:
        st = self.status
        return st is not None and st.state in (VlaStatus.STATE_RECORDING, VlaStatus.STATE_PAUSED)

    def pause(self) -> tuple:
        return self.command(VlaCommand.Request.PAUSE)

    def start(self) -> tuple:
        return self.command(VlaCommand.Request.RECORD)

    def finish(self, keep: bool) -> dict:
        """SAVE (kept) or DELETE; returns the collection node's answer and status event."""
        seq0 = self.last_event.event_seq if self.last_event else -1
        ok, msg = self.command(VlaCommand.Request.SAVE if keep else VlaCommand.Request.DELETE)
        t0 = time.monotonic()
        done = (VlaStatus.EVENT_SAVED, VlaStatus.EVENT_DISCARDED, VlaStatus.EVENT_DELETED)
        # SAVE answers before the bag integrity check ends; the SAVED event can take > 5 s.
        while time.monotonic() - t0 < 30.0:
            st = self.last_event
            # A late STARTED of this episode can arrive first: wait for the terminal event.
            if st is not None and st.event_seq != seq0 and st.event in done:
                break
            time.sleep(0.05)
        st = self.last_event
        names = {VlaStatus.EVENT_SAVED: 'saved', VlaStatus.EVENT_DISCARDED: 'discarded',
                 VlaStatus.EVENT_DELETED: 'deleted'}
        return {'ok': ok, 'message': msg, 'episode_name': st.episode_name if st else '',
                'event': names.get(st.event, str(st.event)) if st else None,
                'detail': st.detail if st else '', 'elapsed_sec': st.elapsed_sec if st else None}
