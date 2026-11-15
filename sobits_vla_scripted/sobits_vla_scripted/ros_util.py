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

"""rclpy plumbing: a node spun on a background executor, blocking waits on sim time."""

from __future__ import annotations

import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter


class SpinningNode:
    """Owns a node and spins it in a thread so callers can block on futures."""

    def __init__(self, name: str, use_sim_time: bool = True, threads: int = 4) -> None:
        self.node = Node(name, parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, use_sim_time)])
        self.cb = ReentrantCallbackGroup()
        self._exec = MultiThreadedExecutor(num_threads=threads)
        self._exec.add_node(self.node)
        self._thread = threading.Thread(target=self._exec.spin, daemon=True)
        self._thread.start()

    def shutdown(self) -> None:
        self._exec.shutdown()
        self.node.destroy_node()

    @property
    def logger(self):
        return self.node.get_logger()

    def now(self) -> float:
        """Node clock in seconds (sim time when use_sim_time)."""
        return self.node.get_clock().now().nanoseconds * 1e-9

    def sleep(self, seconds: float, wall_timeout: float = None) -> None:
        """Sleep in node-clock time; gives up after wall_timeout (default 5x + 2 s)."""
        start = self.now()
        deadline = time.monotonic() + (wall_timeout or 5.0 * seconds + 2.0)
        while self.now() - start < seconds and time.monotonic() < deadline:
            time.sleep(0.005)


def wait_future(fut, timeout_s: float) -> bool:
    """Block (wall clock) until the future is done; False on timeout."""
    done = threading.Event()
    fut.add_done_callback(lambda _: done.set())
    return done.wait(timeout_s) or fut.done()


def call_service(node, client, req, timeout_s: float, wait_s: float = 2.0):
    """Call a service synchronously; None when unavailable or timed out."""
    if not client.wait_for_service(timeout_sec=wait_s):
        node.get_logger().error('{} unavailable'.format(client.srv_name))
        return None
    fut = client.call_async(req)
    if not wait_future(fut, timeout_s):
        node.get_logger().error('{} timed out'.format(client.srv_name))
        return None
    return fut.result()


def run_action(node, client, goal, timeout_s: float, wait_s: float = 2.0):
    """Send an action goal and block for its result; returns (result, status) or (None, msg)."""
    if not client.wait_for_server(timeout_sec=wait_s):
        return None, 'action server unavailable'
    gfut = client.send_goal_async(goal)
    if not wait_future(gfut, 5.0):
        return None, 'goal send timed out'
    handle = gfut.result()
    if handle is None or not handle.accepted:
        return None, 'goal rejected'
    rfut = handle.get_result_async()
    if not wait_future(rfut, timeout_s):
        handle.cancel_goal_async()
        return None, 'result timed out'
    res = rfut.result()
    return res.result, res.status


def init(args=None) -> None:
    if not rclpy.ok():
        rclpy.init(args=args)
