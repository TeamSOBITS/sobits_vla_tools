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
Simulator pose polling for EpisodeLogger: background poller, cache, goal lookup.

Reads through an injected pose_fn (sobits_sim_worlds ScenePoses: any simulator) so
log_step()/evaluate_termination() never block the control loop on a pose read.
"""

import threading
from typing import Callable, Dict, Optional


# Seconds between goal-pose re-reads.
GOAL_REFRESH_S = 1.0


class ScenePoller:
    """
    Owns the cached robot/block poses and the ~5 Hz background poll thread.

    sim_enabled=False (real robot) skips the poller entirely -- poses stay
    None, matching the pre-split behaviour (lift/fall auto-term unavailable,
    timeout still works).
    """

    def __init__(self, world_name: str, robot_name: str, block_name: str,
                 sim_enabled: bool, goal_name: str = '',
                 goal_lookup_fn: Optional[Callable[[str], Optional[Dict[str, float]]]] = None,
                 pose_fn: Optional[Callable[[str], Optional[Dict[str, float]]]] = None,
                 fixed_robot_pose: Optional[Dict[str, float]] = None,
                 ) -> None:
        self.world_name = world_name
        self.robot_name = robot_name
        self.block_name = block_name
        self.sim_enabled = sim_enabled
        self.goal_name = goal_name
        self._goal_lookup_fn = goal_lookup_fn
        # model name -> pose dict; without one (real robot) every pose is unknown.
        self._pose_fn = pose_fn or (lambda name: None)
        # A robot without a sim entity (floating rig) stands at this world pose.
        self._fixed_robot = dict(fixed_robot_pose) if fixed_robot_pose else None

        self._robot_pose: Optional[Dict[str, float]] = None
        # Bumped on every robot-pose write: the fall check counts distinct readings, not ticks.
        self.robot_seq = 0
        self.cached_block_pose: Optional[Dict[str, float]] = None
        # Bumped by seed(): a poll that started before the episode's fresh read is dropped,
        # else a gz call still in flight from before the reset teleport overwrites it (2026-11-27).
        self._epoch = 0
        self.cached_goal_pose: Optional[Dict[str, float]] = None
        self.lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._goal_thread: Optional[threading.Thread] = None

    @property
    def cached_robot_pose(self) -> Optional[Dict[str, float]]:
        """Latest robot pose; every write bumps robot_seq."""
        return self._robot_pose

    @cached_robot_pose.setter
    def cached_robot_pose(self, value: Optional[Dict[str, float]]) -> None:
        self._robot_pose = value
        self.robot_seq += 1

    def read_robot_seq(self) -> int:
        """Count of robot-pose writes so far; the fall check confirms on new readings only."""
        with self.lock:
            return self.robot_seq

    def start(self) -> None:
        if not self.sim_enabled:
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._thread.start()
        if self.goal_name and self._goal_lookup_fn is not None:
            # Own thread: a slow goal read must not delay the block/robot poses.
            self._goal_thread = threading.Thread(target=self._goal_loop, daemon=True)
            self._goal_thread.start()

    def shutdown(self) -> None:
        self._stop.set()
        for thread in (self._thread, self._goal_thread):
            if thread is not None:
                thread.join(timeout=2.0)

    def read_goal(self) -> Optional[Dict[str, float]]:
        """Return a copy of the cached goal pose -- never blocks on gz."""
        with self.lock:
            return dict(self.cached_goal_pose) if self.cached_goal_pose else None

    def refresh_goal(self) -> None:
        """Blocking goal read into the cache; the goal thread's loop body."""
        goal = self._goal_lookup_fn(self.goal_name) if self._goal_lookup_fn else None
        if goal is not None:
            with self.lock:
                self.cached_goal_pose = goal

    def read_cached(self) -> tuple:
        """Return (robot_pose, block_pose) copies -- never blocks."""
        with self.lock:
            robot = dict(self.cached_robot_pose) if self.cached_robot_pose else None
            block = dict(self.cached_block_pose) if self.cached_block_pose else None
        return robot, block

    def seed(
        self, robot_pose: Optional[Dict[str, float]], block_pose: Optional[Dict[str, float]],
    ) -> None:
        """Overwrite the cache with a fresh blocking read (begin_episode)."""
        with self.lock:
            self._epoch += 1
            if block_pose is not None:
                self.cached_block_pose = block_pose
            if robot_pose is not None:
                self.cached_robot_pose = robot_pose

    def fresh_block_and_robot(self) -> tuple:
        """Blocking read of both poses now, bypassing the poller cache."""
        block = (
            self._pose_fn(self.block_name)
            if (self.sim_enabled and self.block_name) else None
        )
        robot = self._robot_fixed() or (
            self._pose_fn(self.robot_name)
            if (self.sim_enabled and self.robot_name) else None
        )
        return robot, block

    def _robot_fixed(self) -> Optional[Dict[str, float]]:
        return dict(self._fixed_robot) if self._fixed_robot else None

    def _poll_loop(self) -> None:
        while not self._stop.is_set():
            try:
                with self.lock:
                    epoch = self._epoch
                robot = self._robot_fixed() or self._pose_fn(self.robot_name)
                block = self._pose_fn(self.block_name)
                with self.lock:
                    if epoch != self._epoch:
                        continue
                    if robot:
                        self.cached_robot_pose = robot
                    if block:
                        self.cached_block_pose = block
            except Exception:
                pass
            self._stop.wait(timeout=0.2)  # 5 Hz

    def _goal_loop(self) -> None:
        # Re-read so a shoved bowl/bin is scored where it is now.
        while not self._stop.is_set():
            try:
                self.refresh_goal()
            except Exception:
                pass
            self._stop.wait(timeout=GOAL_REFRESH_S)
