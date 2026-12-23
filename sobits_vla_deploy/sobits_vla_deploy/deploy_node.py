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

# refactor-exempt: file over 600 lines, node wiring; play/servo/param modules are a follow-up

from __future__ import annotations

import os
os.environ['PYTORCH_ALLOC_CONF'] = 'expandable_segments:True'

from threading import Lock, Thread  # noqa: E402
from typing import Any, Dict, List, Optional  # noqa: E402

from builtin_interfaces.msg import Duration  # noqa: E402
from geometry_msgs.msg import PoseStamped, Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
import rclpy  # noqa: E402
from rclpy._rclpy_pybind11 import RCLError  # noqa: E402
from rclpy.callback_groups import (  # noqa: E402
    MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup,
)
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import (  # noqa: E402
    DurabilityPolicy, QoSProfile, ReliabilityPolicy,
)
from sensor_msgs.msg import CompressedImage, Image, JointState, Joy  # noqa: E402
from simulation_interfaces.msg import Result as SimResult  # noqa: E402
from simulation_interfaces.srv import ResetSimulation  # noqa: E402
from sobits_interfaces.srv import VlaCommand, VlaUpdateTask  # noqa: E402
from sobits_vla_common import runtime_deps  # noqa: E402
from sobits_vla_common.image_codec import decode_image_message  # noqa: E402
from sobits_vla_common.lerobot_compat import apply_deploy_patches  # noqa: E402
from sobits_vla_common.param_schema import (  # noqa: E402
    declare_from_schema, P, read_schema, Template,
)
from sobits_vla_common.robot_descriptor import (  # noqa: E402
    EE_ROTATION_AXES,
)
from sobits_vla_deploy.action_chunk_buffer import ActionChunkBuffer  # noqa: E402
from sobits_vla_deploy.action_executor import ActionExecutor  # noqa: E402
from sobits_vla_deploy.action_interpolator import ActionInterpolator  # noqa: E402
from sobits_vla_deploy.airoa0_policy import airoa0_bundle, airoa0_config_from_params  # noqa: E402
from sobits_vla_deploy.chunk_feed import ChunkFeed  # noqa: E402
from sobits_vla_deploy.deadman import DeadmanGate, Edge  # noqa: E402
from sobits_vla_deploy.deploy_status_feed import DeployStatusFeed  # noqa: E402
from sobits_vla_deploy.dream_policy import dream_bundle, DreamConfig  # noqa: E402
from sobits_vla_deploy.dream_pose import (  # noqa: E402
    pose_embodiment_from_params, transform as dream_transform,
)
from sobits_vla_deploy.ee_control import resolve_ee_control  # noqa: E402
from sobits_vla_deploy.episode_logger import EpisodeLogger  # noqa: E402
from sobits_vla_deploy.fake_policy import fake_bundle  # noqa: E402
from sobits_vla_deploy.grip_remap import build_remaps, GripRemap  # noqa: E402
from sobits_vla_deploy.inference_engine import InferenceEngine  # noqa: E402
from sobits_vla_deploy.model_checks import check_action_space_matches_model  # noqa: E402
from sobits_vla_deploy.obs_builder import ObsBuilder  # noqa: E402
from sobits_vla_deploy.odom_targets import OdomTargets  # noqa: E402
from sobits_vla_deploy.servo_target_publisher import (  # noqa: E402
    PoseTargetPublisher, ServoTargetPublisher,
)
from std_msgs.msg import Bool, String  # noqa: E402
import tf2_ros  # noqa: E402
from trajectory_msgs.msg import JointTrajectory  # noqa: E402

apply_deploy_patches()


# Static-name params from _configure_parameters only. robot.*, logging.scene_config's
# YAML-derived baselines, and anything using a ParameterDescriptor stay hand-written.
_SCHEMA = {
    'model': {
        'repo_id': P(''),
        'policy_class': P('lerobot.policies.smolvla.modeling_smolvla.SmolVLAPolicy'),
        'device': P('cuda'),
        'use_amp': P(True),
        'use_relative_actions': P(False),
        'default_task_label': P(''),
        'dataset_repo_id': P(''),
        # Dry run: hold-pose stand-in policy, no lerobot/torch needed.
        'fake_policy': P(False),
        # With fake_policy: replay an episode of a local LeRobot dataset instead of holding still.
        # The demo's frame (base_footprint) is put on the robot's at PLAY. '' = off.
        'replay': {
            'dataset': P(''),
            'episode': P(0),
            'speed': P(1.0),
            'approach_s': P(4.0),  # from the measured pose to the demo's first
            'latency_s': P(0.15),  # pretended inference time
        },
        # Dream-1 (Dream Labs) over dream.DreamClient, no lerobot/torch. See README.
        'dream': {
            'enabled': P(False),
            'checkpoint': P('dreamlabs/dream-1-beta'),
            # 'client': the client's IK solves one arm from arm_file (action_space joint).
            # 'own': TCP poses via TF + the servo bridge, both arms (action_space ee).
            'ik': P('client'),
            # JSON arm file (urdf/base/flange/tcp/approach/jaw/rest), written by
            # `dreamcli tcp`; a relative path is under this package's source config/.
            'arm_file': P(''),
            'arm_group': P(''),
            'hand_group': P(''),
            'scene_camera': P(''),
            'wrist_camera': P(''),
            # Hand-group joint targets (descriptor order) at grip 1 and grip 0.
            'hand_open': P([0.0]),
            'hand_closed': P([0.0]),
            # Joints reported as the model's parked left arm; empty = zeros.
            'parked_joints': P([0.0]),
            # Camera ticks handed to the client; it keeps 9 frames 0.2 s apart.
            'tick_hz': P(10.0),
            # ik 'own': one block per model side (both can drive an arm). Literal twice:
            # test_config_schemas execs this dict alone.
            'right': {
                # Descriptor ee name this side drives; '' = parked at parked_pose.
                'ee': P(''),
                'hand_group': P(''),
                'wrist_camera': P(''),
                # Hand-group joint targets (descriptor order) at grip 1 and grip 0.
                'hand_open': P([0.0]),
                'hand_closed': P([0.0]),
                # TF frame of the arm base: x forward, y to the arm's left, z up (YAM's).
                'base_frame': P(''),
                # TCP in the descriptor ee_link frame, measured with `dreamcli tcp` (the
                # point between the closed fingertips, the way they point, the way they
                # close). Never estimated from the URDF.
                'tcp_xyz': P([0.0]),
                'tcp_approach': P([0.0]),
                'tcp_jaw': P([0.0]),
                # Parked side: [x, y, z, rx, ry, rz] of its TCP in base_frame; grip open.
                'parked_pose': P([0.0]),
            },
            'left': {
                # Descriptor ee name this side drives; '' = parked at parked_pose.
                'ee': P(''),
                'hand_group': P(''),
                'wrist_camera': P(''),
                # Hand-group joint targets (descriptor order) at grip 1 and grip 0.
                'hand_open': P([0.0]),
                'hand_closed': P([0.0]),
                # TF frame of the arm base: x forward, y to the arm's left, z up (YAM's).
                'base_frame': P(''),
                # TCP in the descriptor ee_link frame, measured with `dreamcli tcp` (the
                # point between the closed fingertips, the way they point, the way they
                # close). Never estimated from the URDF.
                'tcp_xyz': P([0.0]),
                'tcp_approach': P([0.0]),
                'tcp_jaw': P([0.0]),
                # Parked side: [x, y, z, rx, ry, rz] of its TCP in base_frame; grip open.
                'parked_pose': P([0.0]),
            },
        },
        # AIRoA-0 (A-0) over its HTTP policy server (own venv), no lerobot/torch. See README.
        'airoa0': {
            'enabled': P(False),
            'server_url': P('http://127.0.0.1:8000'),
            # a0: AIRoA-0 (11/20, tip-relative rows);
            # yubi16: yubi-real2sim pi0.5 (9/16, row steps).
            'layout': P('a0'),
            # Lowest z of the ee link and pad tips in the reference frame; -1e9 = no floor.
            'floor_z_m': P(-1.0e9),
            # Finger joint angle = policy opening + this [rad] (yubi-real2sim calibration: -0.102).
            'finger_offset_rad': P(0.0),
            # A-0 tip in the descriptor ee_link frame
            # (tip 0.088 m, ee link 0.055 m on hand_root x).
            'tcp_offset_m': P([0.033, 0.0, 0.0]),
            # Rows of a reply to play (0 = all) and how early a row's finger opening goes out.
            'execute_rows': P(0),
            'finger_lead_rows': P(1),
            'opening_range': P([0.0, 0.7854]),
            # commanded: chunk put on the last row sent (AIRoA's runner); measured: on TF.
            'anchor': P('commanded'),
            'max_step_mm': P(40.0),
            'max_step_deg': P(10.0),
            'max_row_step_mm': P(100.0),
            'max_row_step_deg': P(30.0),
            'timeout_s': P(30.0),
            'seed': P(0),
            'left': {
                'ee': P('left'),
                'hand_group': P('hand_left'),
                # '' takes the group's first joint (YUBI: the driven finger).
                'finger_joint': P(''),
                'wrist_camera': P('hand_left_camera'),
                # false holds this arm where it is and only reports its pose.
                'drive': P(True),
            },
            'right': {
                'ee': P('right'),
                'hand_group': P('hand_right'),
                # '' takes the group's first joint (YUBI: the driven finger).
                'finger_joint': P(''),
                'wrist_camera': P('hand_right_camera'),
                # false holds this arm where it is and only reports its pose.
                'drive': P(True),
            },
        },
        # 'joint': arm groups command joint trajectories directly (default).
        # 'ee': the policy emits absolute ee.{arm}.* poses instead of arm
        # joint angles, streamed to the sobits_teleop servo bridge; arm
        # groups must be excluded via robot.exclude.groups in that mode.
        'action_space': P('joint'),
        # EE rotation of the checkpoint's ee.* features: rotvec (rx,ry,rz) or
        # rpy (roll,pitch,yaw); quat is refused -- ObsBuilder/servo can't emit it.
        'ee_rotation': P('rotvec'),
    },
    'status': {
        'rate_hz': P(1.0),
    },
    'ee_servo': {
        # servo: MoveIt Servo, targets in the EE reference frame. wbc: sobits_wbc, targets in
        # odom_frame; it also moves the lift and the base, which the policy must not command.
        'tracker': P('servo'),
        'odom_frame': P('odom'),
        # sobits_wbc mode, read by the launch: arm_only, arm_lift or whole_body.
        'wbc_mode': P('whole_body'),
        # 0.3 m/s at the default 10 Hz control_hz -- caps how far one control
        # step may move a servo target, independent of the policy's own output.
        'max_lin_step_m': P(0.03),
        'max_ang_step_rad': P(0.15),
        # Max lead of a target over the measured EE pose; a stalled arm must
        # not bank a chunk's worth of steps and lunge when it frees up.
        'max_lag_m': P(0.10),
        'max_lag_rad': P(0.5),
        # Extra MoveIt Servo params for this config, read by the launch (launch_helpers).
        'servo_params_file': P(''),
        # Floating rig (pose_action ee entries): each arm's hand-root
        # PoseStamped topic, {side} = ee name.
        'pose_target_topic': P('hand_{side}/pose_target'),
        # Start ramp after PLAY (Dream docs: >= 2 s, joints <= 0.5 rad/s): these speeds cap
        # the first ramp_s of published steps. 0 = off.
        'ramp_s': P(0.0),
        'ramp_max_lin_mps': P(0.15),
        'ramp_max_ang_radps': P(0.5),
    },
    'runtime': {
        'control_hz': P(10.0),
        'actions_per_chunk': P(50),
        'chunk_size_threshold': P(0.6),
        'aggregate_fn_name': P('weighted_average'),
        'async_enabled': P(True),
        'single_step_mode': P(False),
        # Chunked-mode Nx control rate via linear interp; 1 = off (default).
        'action_interpolation_multiplier': P(1),
    },
    'rtc': {
        'enabled': P(True),
        'execution_horizon': P(10),
        'max_guidance_weight': P(10.0),
        'prefix_attention_schedule': P('EXP'),
        'inference_delay': P(4),
        'debug': P(False),
    },
    'gamepad': {
        # Gamepad input arrives via the shared GamepadClient node, which
        # calls the VlaCommand service below; no direct /joy subscription.
        'command_service': P('~/command'),
        # Deadman trigger (real robot): actions commanded only while held.
        'controller': P('quest'),
        '<item>': Template('gamepad.controller', {
            'button_mapping': {'deploy': {'safety': {
                'enabled': P(False),
                'trigger_index': P(-4),
                'joy_timeout_s': P(0.5),
            }}},
        }),
    },
    'logging': {
        'enabled': P(False),
        'log_dir': P('/tmp/vla_logs'),
        # Frame the logged EE pose is measured in: the robot's world-pose
        # frame, so the logger can compose ee_pose into world coordinates.
        'ee_frame': P('base_footprint'),
        # Descriptor ee[].name logged (and scored by grasp_radius_m); '' = the first arm.
        'ee_name': P(''),
        # world_reset config YAML: its world_reset.task gives the world
        # and the rest poses (logger baselines).
        'scene_config': P(''),
    },
    'task': {
        'mode': P('pick'),
        'common': {
            'tilt_threshold_deg': P(30.0),
            'episode_timeout_s': P(60.0),
            # Grace period after PLAY during which a success crossing is
            # ignored, so the world reset settling cannot be scored as a pick.
            'success_settle_s': P(2.0),
            'fall_z_drop_m': P(0.15),
            'robot_model_name': P(''),
            # [x, y, yaw] in the world of a robot without a sim entity (floating
            # rigs: the rig spot), so the EE is logged in the world; [0.0] = none.
            'robot_world_pose': P([0.0]),
            'tracked_model_name': P(''),
        },
        # lift_success_m appears in both: 'place' needs a lift before the
        # object can count as placed.
        # lift_hold_s: the object must stay lifted this long (sim s) before
        # success_lift; 0 = first crossing counts (a bounce can score).
        # grasp_radius_m: the lift counts only while the object is within this
        # distance of the EE (0 = off); an object riding on the hand scored.
        'pick': {'lift_success_m': P(0.05), 'lift_hold_s': P(0.0), 'grasp_radius_m': P(0.0)},
        'place': {
            'lift_success_m': P(0.05),
            'goal_model_name': P(''),
            'place_radius_m': P(0.12),
            'place_settle_s': P(1.0),
            # Object must also be below this world z to count as placed
            # (0 = no height condition).
            'place_z_max_m': P(0.0),
            # Abort an episode whose object is lying low and away from the
            # goal for this long (sim seconds). 0 disables.
            'drop_abort_s': P(0.0),
            'drop_abort_z_max_m': P(0.0),
        },
    },
    'reset': {
        # sobits_sim_worlds world_reset_node (ResetSimulation, SCOPE_STATE:
        # robot to its reset pose, task re-drawn); its world_reset.task.
        'world_service': P('world_reset_node/reset_simulation'),
        # world_reset config this deploy config needs (a stem in sobits_vla_common
        # config/, or a path). Read by the launch when world_reset_scene:= is not
        # given; '' = world_reset_<robot_name>. Not read by this node.
        'world_reset_scene': P(''),
        # Keep above the reset node's worst case, else resets overlap.
        'timeout_s': P(45.0),
    },
}


class JointGroupConfig:
    def __init__(
        self,
        name: str,
        command_topic: str,
        joints_ros: List[str],
        features: List[str],
        max_joint_delta: float = 0.0,
        remap: Optional[GripRemap] = None,
    ):
        self.name = name
        self.command_topic = command_topic
        self.joints_ros = joints_ros
        self.features = features
        self.max_joint_delta = max_joint_delta
        # Set: one model gripper feature drives all joints_ros (another hand's model).
        self.remap = remap


class LeRobotDeployNode(Node):
    def __init__(self) -> None:
        super().__init__('sobits_vla_deploy')
        self._configure_parameters()
        if self._dream_enabled:
            runtime_deps.ensure({
                'dream': 'pip install dreamlabs dreamlabs-client; launch with dream_env:=<venv>',
            })
        elif not (self._model_fake_policy or self._airoa0_enabled):
            runtime_deps.ensure({
                'lerobot': 'pip install lerobot[training]~=0.6.0',
                'huggingface_hub': 'pip install huggingface_hub',
                'safetensors': 'pip install lerobot[training]~=0.6.0',
            })

        from sobits_vla_common.lerobot_adapter import describe
        seam = describe()
        self.get_logger().info(
            f'lerobot seam: version={seam["version"]} available={seam["available"]} '
            f'is_v06={seam["is_v06"]} unresolvable={seam["unresolvable"]}'
        )

        self._cb_group = ReentrantCallbackGroup()
        self._lock = Lock()
        self._reset_lock = Lock()
        self._episode_start_lock = Lock()

        self._load_robot_profile()

        self._init_policy()
        self._init_collaborators()
        self._init_io()
        self._init_logging()

        self.get_logger().info(
            'Loaded profile {!r} with {} joint features, {} cameras. '
            'Async={}, RTC={}.'.format(
                self._active_profile,
                len(self._joint_features),
                len(self._camera_names),
                self._async_enabled,
                self._rtc_enabled,
            )
        )

    def _init_policy(self) -> None:
        action_keys = self._joint_features + self._mobile_base_features + self._ee_features
        if self._model_fake_policy and self._replay.dataset:
            self._apply_bundle(self._replay_bundle(action_keys))
        elif self._model_fake_policy:
            self._apply_bundle(fake_bundle(action_keys, self._actions_per_chunk))
            self.get_logger().warning('model.fake_policy: holding pose, no real inference.')
        elif self._dream_enabled:
            # Rows play on the sim clock: time the calls on it too (RTF < 1 under the client).
            self._apply_bundle(dream_bundle(
                self._dream_config(), action_keys, self._actions_per_chunk,
                logger=self.get_logger(),
                now_fn=lambda: self.get_clock().now().nanoseconds * 1e-9))
            # Connects and picks the model; nothing is sent and nothing moves until PLAY.
            self._policy.connect()
            self.get_logger().warning(
                'model.dream: {!r} via dream.DreamClient (ik {}) drives {}.'.format(
                    self._dream.checkpoint, self._dream.ik,
                    self._policy.embodiment.driven_features))
        elif self._airoa0_enabled:
            self._apply_bundle(airoa0_bundle(
                self._airoa0_config(), action_keys, self._actions_per_chunk,
                logger=self.get_logger(),
                now_fn=lambda: self.get_clock().now().nanoseconds * 1e-9))
            # Reads the server's metadata; nothing is sent and nothing moves until PLAY.
            self._policy.connect()
            self.get_logger().warning('model.airoa0: policy server {} drives {}.'.format(
                self._airoa0.server_url,
                [s for s, a in self._policy.cfg.sides.items() if a.drive]))
        else:
            self._apply_bundle(self._load_policy_bundle())
        self._check_model_flags()

    def _replay_bundle(self, action_keys: List[str]) -> Any:
        """model.replay.* -> a policy that plays one dataset episode."""
        from sobits_vla_deploy.replay_policy import load_episode, replay_bundle, ReplayPolicy

        if self._ee_tracker != 'wbc':
            raise RuntimeError('model.replay needs ee_servo.tracker: wbc (it places the demo in '
                               'the odometry frame).')
        columns, fps, frame = load_episode(self._replay.dataset, self._replay.episode)
        self.get_logger().warning('model.replay: episode {} of {}, no inference.'.format(
            self._replay.episode, self._replay.dataset))
        return replay_bundle(ReplayPolicy(
            columns, fps, action_keys, self._actions_per_chunk, self._control_hz,
            self._ee_rotation, now_fn=lambda: self.get_clock().now().nanoseconds * 1e-9,
            pose_fn=lambda: self._odom_targets.reference_pose(),
            origin_fn=lambda: self._odom_targets.reference_pose(frame),
            speed=float(self._replay.speed), approach_s=float(self._replay.approach_s),
            latency_s=float(self._replay.latency_s), logger=self.get_logger()))

    def _init_odom_targets(self) -> None:
        """With the whole-body controller, targets are fixed in the odometry frame."""
        self._odom_targets: Optional[OdomTargets] = None
        if self._ee_tracker != 'wbc':
            return
        self._check_wbc_setup()
        frames = sorted({ref for _, _, ref in self._ee_state_specs})
        if len(frames) != 1:
            raise RuntimeError(f'EE control needs one reference_frame, got {frames}.')
        self._odom_targets = OdomTargets(
            [name for name, _, _ in self._ee_state_specs], frames[0], self._ee_odom_frame,
            self._ee_rotation, self._tf_buffer)

    def _check_wbc_setup(self) -> None:
        """Refuse what the controller would fight or what assumes that the base stands still."""
        problems = []
        if self._action_space != 'ee' or any(s.is_pose_action for s in self._ee_control):
            problems.append('it needs model.action_space: ee and a robot with arms')
        if self._mobile_base_features:
            problems.append('the controller drives the base: set robot.exclude.mobile_base: true')
        both = sorted({g.name for g in self._joint_groups} & set(self._wbc_groups()))
        if both:
            problems.append(f'the controller drives {both}: add them to robot.exclude.groups')
        if self._rtc_enabled:
            problems.append('RTC mixes chunks from different base poses: set rtc.enabled: false')
        if self._airoa0_enabled and str(self._airoa0.anchor) != 'measured':
            problems.append('set model.airoa0.anchor: measured')
        if problems:
            raise RuntimeError('ee_servo.tracker is wbc: ' + '; '.join(problems) + '.')

    def _wbc_groups(self) -> List[str]:
        """Joint groups sobits_wbc moves on this robot, from its tuning file."""
        from ament_index_python.packages import get_package_share_directory
        import yaml

        robot = str(self.get_parameter('robot.descriptor_id').value)
        path = os.path.join(get_package_share_directory('sobits_wbc'), 'config', robot + '.yaml')
        with open(path) as f:
            return list(yaml.safe_load(f)['groups'])

    def _airoa0_config(self) -> Any:
        """model.airoa0.* -> Airoa0Config; both arms must go through the servo bridge."""
        if self._action_space != 'ee' or self._ee_rotation != 'rotvec':
            raise RuntimeError(
                'model.airoa0 streams tip poses to the servo bridge: set '
                'model.action_space: ee and model.ee_rotation: rotvec.')
        try:
            return airoa0_config_from_params(
                self._airoa0, {g.name: list(g.features) for g in self._joint_groups},
                list(self._camera_names), [name for name, _, _ in self._ee_state_specs])
        except ValueError as exc:
            raise RuntimeError(str(exc)) from None

    def _dream_config(self) -> Any:
        """model.dream.* -> the embodiment adapter DreamPolicy drives, per model.dream.ik."""
        route = str(self._dream.ik).strip().lower()
        chunk = self._actions_per_chunk
        # Refill lands when this many rows of a chunk have played: the client's execution horizon.
        horizon = max(chunk - int(chunk * self._chunk_size_threshold), 1)
        try:
            if route == 'own':
                if self._action_space != 'ee' or self._ee_rotation != 'rotvec':
                    raise RuntimeError(
                        'model.dream.ik "own" streams TCP poses to the servo bridge: set '
                        'model.action_space: ee and model.ee_rotation: rotvec.')
                return pose_embodiment_from_params(
                    self._dream, {g.name: list(g.features) for g in self._joint_groups},
                    list(self._camera_names),
                    {name: (src, tgt) for name, src, tgt in self._ee_state_specs},
                    self._control_hz, horizon)
            if route != 'client':
                raise RuntimeError(f'model.dream.ik must be "client" or "own", got {route!r}')
            if self._action_space != 'joint':
                raise RuntimeError(
                    'model.dream.ik "client" commands arm joints: set model.action_space: joint.')
            return self._dream_joint_config(horizon)
        except ValueError as exc:
            raise RuntimeError(str(exc)) from None

    def _dream_joint_config(self, horizon: int) -> DreamConfig:
        """model.dream.* (ik client) -> DreamConfig, names checked against the active profile."""
        from sobits_vla_common.output_root import output_root
        d = self._dream
        groups = {g.name: g for g in self._joint_groups}
        for key in ('arm_group', 'hand_group'):
            if str(getattr(d, key)) not in groups:
                raise RuntimeError('model.dream.{} {!r} is not an active joint group: {}'.format(
                    key, getattr(d, key), sorted(groups)))
        if str(d.scene_camera) not in self._camera_names:
            raise RuntimeError('model.dream.scene_camera {!r} is not an active camera: {}'
                               .format(d.scene_camera, self._camera_names))
        if str(d.wrist_camera) and str(d.wrist_camera) not in self._camera_names:
            raise RuntimeError('model.dream.wrist_camera {!r} is not an active camera: {}'
                               .format(d.wrist_camera, self._camera_names))
        arm_file = os.path.expanduser(str(d.arm_file))
        if not arm_file:
            raise RuntimeError('model.dream.arm_file is required: the file `dreamcli tcp` writes.')
        if not os.path.isabs(arm_file):
            config_dir = output_root('sobits_vla_deploy', 'config', anchor_file=__file__)
            arm_file = str(config_dir / arm_file)
        return DreamConfig(
            checkpoint=str(d.checkpoint), arm_file=arm_file,
            arm_features=list(groups[str(d.arm_group)].features),
            hand_features=list(groups[str(d.hand_group)].features),
            hand_open=[float(v) for v in d.hand_open],
            hand_closed=[float(v) for v in d.hand_closed],
            scene_camera=str(d.scene_camera), wrist_camera=str(d.wrist_camera),
            parked_joints=[float(v) for v in d.parked_joints],
            row_hz=self._control_hz, execution_horizon=horizon,
        )

    def _dream_tick(self) -> None:
        """Hand DreamClient the newest frames and state; it keeps the 0.2 s window itself."""
        embodiment = self._policy.embodiment
        if self._ee_state_specs:
            # ik 'own' reads the EE poses: PLAY snapshots alone would leave them stale/zero.
            self._obs_builder.refresh_ee_state(self._tf_buffer)
            if not embodiment.ready() and not embodiment.ensure_frames(self._tf_matrix):
                self.get_logger().warning(
                    'Dream: arm base frames not in TF yet.', throttle_duration_sec=5.0)
                return
        images, state = self._obs_builder.snapshot_raw()
        try:
            self._policy.observe(images, state, self._obs_builder.snapshot_stamps())
        except Exception as exc:
            self.get_logger().warning(
                'Dream observation tick failed: {}'.format(exc), throttle_duration_sec=5.0)

    def _tf_matrix(self, parent: str, child: str) -> Optional[Any]:
        """Look up child's pose in parent as a 4x4; None when TF has no transform yet."""
        pose = self._obs_builder.get_ee_pose(self._tf_buffer, parent, child)
        if pose is None:
            return None
        from scipy.spatial.transform import Rotation
        return dream_transform(pose[:3], Rotation.from_euler('xyz', pose[3:6]).as_matrix())

    def _load_policy_bundle(self):
        # Imported here: policy_loader pulls torch, absent in the fake dry run.
        from sobits_vla_deploy.policy_loader import PolicyLoader
        loader = PolicyLoader(
            model_repo_id=self._model_repo_id,
            policy_class_path=self._policy_class_path,
            model_device=self._model_device,
            model_use_amp=self._model_use_amp,
            model_dataset_repo_id=self._model_dataset_repo_id,
            rtc_enabled=self._rtc_enabled,
            rtc_execution_horizon=self._rtc_execution_horizon,
            rtc_max_guidance_weight=self._rtc_max_guidance_weight,
            rtc_prefix_attention_schedule=self._rtc_prefix_attention_schedule,
            rtc_inference_delay=self._rtc_inference_delay,
            rtc_debug=self._rtc_debug,
            control_hz=self._control_hz,
            logger=self.get_logger(),
        )
        return loader.load_policy(
            self._joint_features, self._mobile_base_features, self._ee_features
        )

    def _apply_bundle(self, bundle) -> None:
        self._policy = bundle.policy
        self._rtc_enabled = bundle.rtc_enabled
        self._model_action_feature_names = bundle.model_action_feature_names
        self._model_use_relative_actions = bundle.model_use_relative_actions
        self._model_ee_relative = bundle.model_ee_relative
        self._model_ee_rotation = bundle.model_ee_rotation
        self._expected_state_dim = bundle.expected_state_dim
        self._preprocessor = bundle.preprocessor
        self._postprocessor = bundle.postprocessor

    def _check_model_flags(self) -> None:
        # model.use_relative_actions was dead (checkpoint always won silently);
        # enforce that an explicit config value agrees with the checkpoint.
        if (
            self._model_use_relative_actions_set
            and self._model_use_relative_actions_param != self._model_use_relative_actions
        ):
            raise RuntimeError(
                'model.use_relative_actions={} but checkpoint {!r} resolves '
                'to use_relative_actions={} -- refusing to guess which is '
                'correct.'.format(
                    self._model_use_relative_actions_param,
                    self._model_repo_id,
                    self._model_use_relative_actions,
                )
            )
        self._check_action_space_matches_model()

    def _check_action_space_matches_model(self) -> None:
        check_action_space_matches_model(
            action_space=self._action_space, ee_rotation=self._ee_rotation,
            rtc_enabled=self._rtc_enabled, model_repo_id=self._model_repo_id,
            model_action_feature_names=self._model_action_feature_names,
            model_ee_rotation=self._model_ee_rotation,
            model_ee_relative=self._model_ee_relative,
            model_use_relative_actions=self._model_use_relative_actions,
        )

    def _relative_state_period(self) -> Optional[float]:
        """1 / dataset fps when the checkpoint's preprocessor uses the relative EE state."""
        if self._preprocessor is None:
            return None
        from sobits_vla_common.ee_relative_processor import relative_state_period

        period = relative_state_period(self._preprocessor)
        if period is not None:
            if not self._ee_state_specs:
                raise RuntimeError('relative EE state model but no ee_state_specs to read TF from')
            self.get_logger().info(
                f'Relative EE state: pose records over {period:.3f} s from TF.')
        return period

    def _init_collaborators(self) -> None:
        self._obs_builder = ObsBuilder(
            joint_features=self._joint_features,
            mobile_base_features=self._mobile_base_features,
            camera_names=self._camera_names,
            ee_state_specs=self._ee_state_specs,
            ee_rotation=self._ee_rotation,
        )
        self._obs_builder.relative_pose_period = self._relative_state_period()

        self._play_enabled = False

        self._chunk_buffer = ActionChunkBuffer(self._aggregate_fn_name)
        self._interpolator = ActionInterpolator(self._action_interpolation_multiplier)

        self._task_label = str(self.get_parameter('model.default_task_label').value)
        self._status = DeployStatusFeed(
            self, self._model_repo_id, self._safety_enabled, self._task_label,
            self._status_rate_hz,
        )

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self._cmd_vector: Dict[str, float] = {}
        self._init_odom_targets()

        self._chunk_feed = ChunkFeed(
            self, self._control_hz, self._camera_topics,
            {e.name: [e.source_frame, e.target_frame] for e in self._ee_poses
             if getattr(e, 'active', True)},
            self._ee_rotation, self._joint_states_topic)
        self._inference_engine = InferenceEngine(
            policy=self._policy,
            model_device=self._model_device,
            model_use_amp=self._model_use_amp,
            control_hz=self._control_hz,
            actions_per_chunk=self._actions_per_chunk,
            chunk_size_threshold=self._chunk_size_threshold,
            async_enabled=self._async_enabled,
            single_step_mode=self._single_step_mode,
            rtc_enabled=self._rtc_enabled,
            rtc_inference_delay=self._rtc_inference_delay,
            preprocessor=self._preprocessor,
            postprocessor=self._postprocessor,
            expected_state_dim=self._expected_state_dim,
            model_action_feature_names=self._model_action_feature_names,
            model_use_relative_actions=self._model_use_relative_actions,
            joint_features=self._joint_features,
            mobile_base_features=self._mobile_base_features,
            relative_exclude_features=self._relative_exclude_features,
            ee_features=self._ee_features,
            logger=self.get_logger(),
            predict_fn=(
                self._policy.predict if (
                    self._model_fake_policy or self._dream_enabled or self._airoa0_enabled
                ) else None
            ),
            on_chunk=self._status.chunk,
            chunk_feed=self._chunk_feed,
            anchor_fn=self._odom_targets.anchor if self._odom_targets else None,
            # Dream-1: the client paces the calls (refill_due), not the chunk threshold.
            refill_due_fn=self._policy.refill_due if self._dream_enabled else None,
        )
        self._inference_engine.update_task_label(self._task_label)

    def _init_subscriptions(self) -> QoSProfile:
        # Split out of _init_io (R2 80-line cap); same construction order.
        qos = QoSProfile(depth=1)

        self._play_sub = self.create_subscription(
            Bool,
            '~/play',
            self._on_play,
            qos,
            callback_group=self._cb_group,
        )
        self._task_sub = self.create_subscription(
            String,
            '~/task',
            self._on_task,
            qos,
            callback_group=self._cb_group,
        )
        self._joint_sub = self.create_subscription(
            JointState,
            self._joint_states_topic,
            self._on_joint_state,
            qos,
            callback_group=self._cb_group,
        )

        self._odom_sub = None
        if self._odom_topic:
            self._odom_sub = self.create_subscription(
                Odometry,
                self._odom_topic,
                self._on_odom,
                qos,
                callback_group=self._cb_group,
            )

        # Camera drivers publish BEST_EFFORT; a RELIABLE subscriber is an
        # incompatible QoS match and silently gets nothing — no error at all.
        image_qos = QoSProfile(depth=1)
        image_qos.reliability = ReliabilityPolicy.BEST_EFFORT

        self._camera_subs = []
        for cam_name, cam_topic in self._camera_topics.items():
            is_compressed = self._camera_compressed.get(cam_name, False)
            msg_type = CompressedImage if is_compressed else Image
            sub = self.create_subscription(
                msg_type,
                cam_topic,
                lambda msg, name=cam_name: self._on_image(msg, name),
                image_qos,
                callback_group=self._cb_group,
            )
            self._camera_subs.append(sub)

        return qos

    def _init_io(self) -> None:
        qos = self._init_subscriptions()

        self._group_publishers = {
            group.name: self.create_publisher(
                JointTrajectory,
                group.command_topic,
                qos,
                callback_group=self._cb_group,
            )
            for group in self._joint_groups
        }

        self._base_pub = None
        if self._mobile_base_cmd_topic:
            self._base_pub = self.create_publisher(
                Twist,
                self._mobile_base_cmd_topic,
                qos,
                callback_group=self._cb_group,
            )

        self._update_task_srv = self.create_service(
            VlaUpdateTask,
            '~/update_task',
            self._on_update_task,
            callback_group=self._cb_group,
        )

        self._command_srv = self.create_service(
            VlaCommand,
            self._command_service,
            self._on_command,
            callback_group=self._cb_group,
        )

        self._step_duration = Duration(
            sec=0,
            nanosec=int((1.0 / (self._control_hz * self._action_interpolation_multiplier)) * 1e9),
        )

        self._action_executor = ActionExecutor(
            joint_groups=self._joint_groups,
            group_publishers=self._group_publishers,
            base_pub=self._base_pub,
            mobile_base_features=self._mobile_base_features,
            max_vel_x=self._max_vel_x,
            max_vel_y=self._max_vel_y,
            max_vel_theta=self._max_vel_theta,
            max_vel_z=self._max_vel_z,
            linear_deadband=self._base_linear_deadband,
            angular_deadband=self._base_angular_deadband,
            step_duration=self._step_duration,
            logger=self.get_logger(),
        )

        # Exclusive: an overlapping tick could act after a stop and preempt the reset pose.
        self._control_timer = self.create_timer(
            1.0 / (self._control_hz * self._action_interpolation_multiplier),
            self._publish_next_action,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )

        self.add_on_set_parameters_callback(self._on_set_parameters)

        self._dream_timer = None
        if self._dream_enabled:
            self._dream_timer = self.create_timer(
                1.0 / max(float(self._dream.tick_hz), 1.0),
                self._dream_tick,
                callback_group=self._cb_group,
            )

        self._init_servo_target_publisher()

        self._inference_engine.start(
            obs_builder=self._obs_builder,
            chunk_buffer=self._chunk_buffer,
            tf_buffer=self._tf_buffer,
        )

    def _init_servo_target_publisher(self) -> None:
        """Wire the sobits_teleop servo bridge interface for model.action_space=='ee'."""
        self._servo_targets: Optional[ServoTargetPublisher] = None
        if self._action_space != 'ee':
            return

        tick_hz = self._control_hz * self._action_interpolation_multiplier
        caps = {
            'max_lin_step_m': self._ee_max_lin_step_m,
            'max_ang_step_rad': self._ee_max_ang_step_rad,
            'max_lag_m': self._ee_max_lag_m,
            'max_lag_rad': self._ee_max_lag_rad,
            'ramp_steps': round(self._ee_ramp_s * tick_hz),
            'ramp_lin_step_m': self._ee_ramp_lin_mps / tick_hz,
            'ramp_ang_step_rad': self._ee_ramp_ang_radps / tick_hz,
            'rotation': self._ee_rotation,
            'logger': self.get_logger(),
        }
        if all(spec.is_pose_action for spec in self._ee_control):
            # Floating rig: the same clamped targets as hand-root poses
            # for the simulator's pose drive.
            frames = {name: (src, ref) for name, src, ref in self._ee_state_specs}
            parents = sorted({ref for _, ref in frames.values()})
            if len(parents) != 1:
                raise RuntimeError(
                    f'pose_action ee entries need one reference_frame, got {parents}.')
            self._servo_targets = PoseTargetPublisher(
                arms=self._ee_control,
                parent_frame=parents[0],
                tf_buffer=self._tf_buffer,
                pose_publishers={
                    spec.ee_pose: self.create_publisher(
                        PoseStamped, self._ee_pose_target_topic.format(side=spec.ee_pose), 10,
                        callback_group=self._cb_group)
                    for spec in self._ee_control
                },
                tcp_frames={name: src for name, (src, _) in frames.items()},
                **caps,
            )
            return

        enable_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        enable_publishers = {
            spec.ee_pose: self.create_publisher(
                Bool, spec.enable_topic, enable_qos, callback_group=self._cb_group,
            )
            for spec in self._ee_control
        }
        tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        # Servo TF parent = the descriptor's EE reference_frame, so observed
        # and commanded poses share one frame. One parent serves every arm.
        parent_frames = sorted({e.target_frame for e in self._ee_poses})
        if len(parent_frames) != 1:
            raise RuntimeError(
                'EE control needs every descriptor ee entry to share one '
                f'reference_frame, got {parent_frames}.'
            )

        self._servo_targets = ServoTargetPublisher(
            arms=self._ee_control,
            parent_frame=self._ee_odom_frame if self._odom_targets else parent_frames[0],
            tf_broadcaster=tf_broadcaster,
            enable_publishers=enable_publishers,
            **caps,
        )

    def _refresh_and_engage_servo(self) -> None:
        """
        Refresh EE state via TF, then engage the servo targets.

        Snapshots only run while PLAY is on, so without this the first
        engage of a session would see the zero-initialized EE state and
        (correctly) refuse to enable the arm.
        """
        if not self._obs_builder.refresh_ee_state(self._tf_buffer):
            self.get_logger().warning(
                'EE state TF refresh failed at engage -- arms with no prior '
                'measurement stay disabled until the trigger is re-pressed.'
            )
            self._servo_targets.disable_tracking()
            return
        self._servo_targets.engage(
            self._measured_targets(), now_msg=self.get_clock().now().to_msg())

    def _measured_targets(self) -> Dict[str, float]:
        """Measured state with the ee poses in the frame of the targets; {} without TF."""
        state = self._obs_builder.state_vector
        return state if self._odom_targets is None else self._odom_targets.to_odom(state) or {}

    def _scene_pose_fn(self) -> Optional[Any]:
        """Pose source of the episode logger in any simulator (ScenePoses); None off sim."""
        if not (self._logging_enabled and self._sim_enabled):
            return None
        from sobits_sim_worlds.sim_control.scene_poses import ScenePoses
        robots = (self._log_robot_model,) if self._log_robot_model else ()
        return ScenePoses(self, uris=self._log_scene_uris, robots=robots,
                          callback_group=self._cb_group)

    def _init_logging(self) -> None:
        self._episode_logger = EpisodeLogger(
            pose_fn=self._scene_pose_fn(),
            log_dir=self._log_dir,
            world_name=self._log_world_name,
            robot_name=self._log_robot_model,
            block_name=self._log_tracked_model,
            spawn_z=self._log_robot_spawn_z,
            block_z=self._log_tracked_z,
            block_z_live=self._log_tracked_live,
            robot_world_pose=self._log_robot_world_pose,
            tilt_threshold_deg=self._log_tilt_deg,
            episode_timeout_s=self._episode_timeout_s,
            lift_success_m=self._lift_success_m,
            lift_hold_s=self._lift_hold_s,
            grasp_radius_m=self._grasp_radius_m,
            success_settle_s=self._success_settle_s,
            goal_name=self._log_goal_model,
            place_radius_m=self._log_place_radius_m,
            place_settle_s=self._log_place_settle_s,
            place_z_max_m=self._log_place_z_max_m,
            drop_abort_s=self._log_drop_abort_s,
            drop_abort_z_max_m=self._log_drop_abort_z_max_m,
            fall_z_drop_m=self._fall_z_drop_m,
            enabled=self._logging_enabled,
            model_repo_id=self._model_repo_id,
            sim_enabled=self._sim_enabled,
            joint_groups={g.name: list(g.features) for g in self._joint_groups},
        )
        if self._logging_enabled:
            self.get_logger().info(
                'Episode logging enabled → {}'.format(self._log_dir)
            )

        # world_reset_node owns teleports + arm reset-pose. Callback runs on
        # the reentrant group so the reset worker thread can block safely.
        self._reset_world_client = self.create_client(
            ResetSimulation, self._reset_world_service,
            callback_group=self._cb_group,
        )

        # Deadman safety trigger state (Joy timestamped with a monotonic
        # clock so a paused sim can't keep a stale press alive).
        self._last_joy: Optional[Joy] = None
        self._last_joy_rx: float = 0.0
        self._deadman = DeadmanGate()
        if self._safety_enabled:
            self._joy_sub = self.create_subscription(
                Joy, 'joy', self._on_joy, QoSProfile(depth=10)
            )
            self.get_logger().info(
                'Safety trigger ENABLED (index {}, joy timeout {:.2f}s) — '
                'actions are commanded only while held.'.format(
                    self._safety_trigger_index, self._safety_joy_timeout_s
                )
            )

        # Sim-time of the current episode start, and a topic the experiment
        # runner listens on to know when an episode has auto-terminated.
        self._episode_t0 = None
        self._episode_done_pub = self.create_publisher(
            String, '~/episode_done', QoSProfile(depth=10)
        )

    def destroy_node(self) -> None:
        # After SIGINT the context is already shut down: nothing can be published, but the
        # engine, policy and episode log below must still close.
        if self._servo_targets is not None and self.context.ok():
            try:
                self._servo_targets.disable_tracking()
            except RCLError as exc:
                self.get_logger().warning(f'servo disable on shutdown failed: {exc}')
        self._inference_engine.stop()
        if hasattr(self._policy, 'close'):
            self._policy.close()
        self._episode_logger.shutdown()
        super().destroy_node()

    def _configure_parameters(self) -> None:  # refactor-exempt: parameter wiring
        declare_from_schema(self, _SCHEMA)
        params = read_schema(self, _SCHEMA)

        self._model_repo_id = str(params.model.repo_id)
        if not self._model_repo_id:
            raise RuntimeError(
                'model.repo_id is required -- refusing to default to a '
                'robot-specific value.'
            )
        self._policy_class_path = str(params.model.policy_class)
        self._model_device = str(params.model.device)
        self._model_use_amp = bool(params.model.use_amp)
        self._model_dataset_repo_id = str(params.model.dataset_repo_id)
        self._model_fake_policy = bool(params.model.fake_policy)
        self._dream = params.model.dream
        self._dream_enabled = bool(params.model.dream.enabled)
        if self._dream_enabled and self._model_fake_policy:
            raise RuntimeError('model.dream.enabled and model.fake_policy are exclusive.')
        self._airoa0 = params.model.airoa0
        self._airoa0_enabled = bool(params.model.airoa0.enabled)
        if self._airoa0_enabled and (self._dream_enabled or self._model_fake_policy):
            raise RuntimeError(
                'model.airoa0.enabled excludes model.dream.enabled and model.fake_policy.')
        self._status_rate_hz = float(params.status.rate_hz)
        self._model_use_relative_actions_param = bool(params.model.use_relative_actions)
        # Only enforce when the config explicitly set this key -- otherwise
        # it's just the declared default, not an operator claim to check.
        self._model_use_relative_actions_set = (
            'model.use_relative_actions' in (getattr(self, '_parameter_overrides', None) or {})
        )
        self._action_space = str(params.model.action_space).strip().lower()
        if self._action_space not in ('joint', 'ee'):
            raise RuntimeError(
                'model.action_space must be "joint" or "ee", got {!r}.'.format(
                    self._action_space
                )
            )
        self._ee_rotation = str(params.model.ee_rotation).strip().lower()
        if self._ee_rotation not in EE_ROTATION_AXES:
            raise RuntimeError(
                'model.ee_rotation must be one of {}, got {!r}.'.format(
                    sorted(EE_ROTATION_AXES), self._ee_rotation
                )
            )
        self._ee_max_lin_step_m = float(params.ee_servo.max_lin_step_m)
        self._ee_max_ang_step_rad = float(params.ee_servo.max_ang_step_rad)
        self._ee_max_lag_m = float(params.ee_servo.max_lag_m)
        self._ee_max_lag_rad = float(params.ee_servo.max_lag_rad)
        self._ee_pose_target_topic = str(params.ee_servo.pose_target_topic)
        self._ee_ramp_s = float(params.ee_servo.ramp_s)
        self._ee_tracker = str(params.ee_servo.tracker).strip().lower()
        if self._ee_tracker not in ('servo', 'wbc'):
            raise RuntimeError(
                f'ee_servo.tracker must be servo or wbc, got {self._ee_tracker!r}.')
        self._ee_odom_frame = str(params.ee_servo.odom_frame)
        self._replay = params.model.replay
        self._ee_ramp_lin_mps = float(params.ee_servo.ramp_max_lin_mps)
        self._ee_ramp_ang_radps = float(params.ee_servo.ramp_max_ang_radps)

        self._control_hz = float(params.runtime.control_hz)
        self._actions_per_chunk = int(params.runtime.actions_per_chunk)
        self._chunk_size_threshold = float(params.runtime.chunk_size_threshold)
        self._aggregate_fn_name = str(params.runtime.aggregate_fn_name)
        self._async_enabled = bool(params.runtime.async_enabled)
        self._single_step_mode = bool(params.runtime.single_step_mode)
        self._action_interpolation_multiplier = int(
            params.runtime.action_interpolation_multiplier
        )

        self._rtc_enabled = bool(params.rtc.enabled)
        self._rtc_execution_horizon = int(params.rtc.execution_horizon)
        self._rtc_max_guidance_weight = float(params.rtc.max_guidance_weight)
        self._rtc_prefix_attention_schedule = str(params.rtc.prefix_attention_schedule)
        self._rtc_inference_delay = int(params.rtc.inference_delay)
        self._rtc_debug = bool(params.rtc.debug)

        self._command_service = str(params.gamepad.command_service)

        self._logging_enabled = bool(params.logging.enabled)
        self._log_dir = str(params.logging.log_dir)
        self._log_ee_frame = str(params.logging.ee_frame)
        self._log_ee_name = str(params.logging.ee_name)
        self._log_tilt_deg = float(params.task.common.tilt_threshold_deg)
        self._episode_timeout_s = float(params.task.common.episode_timeout_s)
        self._success_settle_s = float(params.task.common.success_settle_s)
        self._fall_z_drop_m = float(params.task.common.fall_z_drop_m)
        # Sim vs real from use_sim_time: in sim the reset node teleports and
        # the logger polls gz poses; on real hardware the operator re-stages it.
        self._sim_enabled = bool(self.get_parameter('use_sim_time').value)
        self._reset_world_service = str(params.reset.world_service)
        self._reset_timeout_s = float(params.reset.timeout_s)
        # Template-expanded: safety lives under the controller name Template
        # resolved (gamepad.<controller>.button_mapping.deploy.safety).
        controller_name = str(params.gamepad.controller)
        safety = getattr(params.gamepad, controller_name).button_mapping.deploy.safety
        self._safety_enabled = bool(safety.enabled)
        self._safety_trigger_index = int(safety.trigger_index)
        self._safety_joy_timeout_s = float(safety.joy_timeout_s)
        # Optional: without it, fall detection is unavailable but the EE-frame
        # metrics and lift/place scoring still work.
        self._log_robot_model = str(params.task.common.robot_model_name)
        rwp = [float(v) for v in params.task.common.robot_world_pose]
        if len(rwp) not in (1, 3):
            raise RuntimeError(
                'task.common.robot_world_pose must be [x, y, yaw], got {}'.format(rwp))
        self._log_robot_world_pose = (
            {'x': rwp[0], 'y': rwp[1], 'z': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': rwp[2]}
            if len(rwp) == 3 else None)
        self._log_tracked_live = False
        self._log_tracked_model = str(params.task.common.tracked_model_name)
        # Only the selected mode's block is read, so a stale goal under
        # task.place can't leak into 'pick'. Unknown mode is a config error.
        self._task_mode = str(params.task.mode).strip().lower()
        if self._task_mode not in ('pick', 'place'):
            raise RuntimeError(
                'task.mode must be "pick" or "place", got {!r}.'.format(
                    self._task_mode
                )
            )
        self._lift_success_m = float(
            getattr(params.task, self._task_mode).lift_success_m
        )
        self._lift_hold_s = float(
            getattr(getattr(params.task, self._task_mode), 'lift_hold_s', 0.0)
        )
        self._grasp_radius_m = float(
            getattr(getattr(params.task, self._task_mode), 'grasp_radius_m', 0.0)
        )
        self._log_goal_model = ''
        self._log_place_radius_m = float(params.task.place.place_radius_m)
        self._log_place_z_max_m = float(params.task.place.place_z_max_m)
        self._log_drop_abort_s = float(params.task.place.drop_abort_s)
        self._log_drop_abort_z_max_m = float(params.task.place.drop_abort_z_max_m)
        self._log_place_settle_s = float(params.task.place.place_settle_s)
        if self._task_mode == 'place':
            self._log_goal_model = str(params.task.place.goal_model_name)
            if not self._log_goal_model:
                raise RuntimeError(
                    'task.mode is "place" but task.place.goal_model_name is '
                    'unset -- there is nothing to place into.'
                )
        self._load_scene_baselines()
        self._actions_per_chunk = max(self._actions_per_chunk, 1)
        self._control_hz = max(self._control_hz, 1.0)
        self._chunk_size_threshold = min(max(self._chunk_size_threshold, 0.0), 1.0)
        self._action_interpolation_multiplier = max(self._action_interpolation_multiplier, 1)

    def _load_robot_profile(self) -> None:  # refactor-exempt: descriptor -> node fields wiring
        self.declare_parameter('robot.descriptor_id', '')
        desc_id = str(self.get_parameter('robot.descriptor_id').value)

        if not desc_id:
            raise RuntimeError(
                'robot.descriptor_id is unset -- refusing to default to a '
                'robot-specific profile. Set it to a descriptor id under '
                '<id>_description/config/<id>.robot.yaml.'
            )

        from sobits_vla_common.robot_descriptor import load_robot_descriptor
        from sobits_vla_common.robot_overrides import robot_overrides_from_params
        # xacro arg overrides as "name=value" (e.g. hand_left_type=yubi): picks the
        # descriptor's `requires` variants; [''] stands for none.
        self.declare_parameter('robot.descriptor_args', [''])
        desc_args = dict(
            item.split('=', 1)
            for item in self.get_parameter('robot.descriptor_args').value if '=' in item)
        desc = load_robot_descriptor(desc_id, overrides=robot_overrides_from_params(
            getattr(self, '_parameter_overrides', None) or {}), args=desc_args)
        self._active_profile = desc_id

        # Trim the shared descriptor to the subset this model drives. Unknown
        # names raise, so a typo fails loudly instead of running a wrong body.
        self.declare_parameter('robot.exclude.groups', [''])
        self.declare_parameter('robot.exclude.cameras', [''])
        self.declare_parameter('robot.exclude.ee', [''])
        self.declare_parameter('robot.exclude.joints', [''])
        self.declare_parameter('robot.exclude.mobile_base', False)

        # Deprecated: robot.exclude.ee_poses was renamed to robot.exclude.ee.
        # rclpy silently ignores yaml params that were never declared, so an
        # old config setting exclude.ee_poses would otherwise stop excluding
        # without warning -- declare it and reject it loudly instead.
        self.declare_parameter('robot.exclude.ee_poses', [''])
        self._check_no_deprecated_exclude_ee_poses(self._str_list('robot.exclude.ee_poses'))

        desc = desc.filtered(
            exclude_groups=self._str_list('robot.exclude.groups'),
            exclude_cameras=self._str_list('robot.exclude.cameras'),
            exclude_ee=self._str_list('robot.exclude.ee'),
            exclude_joints=self._str_list('robot.exclude.joints'),
        )
        active_groups_list = [g.name for g in desc.active_groups]
        active_cameras_list = [c.name for c in desc.active_cameras]
        active_mobile_base = not bool(
            self.get_parameter('robot.exclude.mobile_base').value
        )

        self._joint_states_topic = desc.joint_states_topic
        self._joint_groups = []
        self._joint_features = []
        self._joint_feature_to_ros = {}
        remaps = self._grip_remaps(desc_id, desc_args)
        self._remaps = list(remaps.values())
        self._ee_poses = desc.ee_poses or []
        self._configure_ee_control(desc, active_groups_list)

        for group in desc.groups:
            if group.name in active_groups_list and group.name in remaps:
                r = remaps[group.name]
                self._joint_groups.append(JointGroupConfig(
                    name=group.name, command_topic=group.command_topic, joints_ros=r.joints,
                    features=[r.feature], max_joint_delta=group.max_joint_delta, remap=r))
                self._joint_features.append(r.feature)
                self.get_logger().info('{}: model gripper {} -> {} joints (close..open states)'
                                       .format(group.name, r.feature, len(r.joints)))
            elif group.name in active_groups_list:
                joints_ros = [j.ros_name for j in group.joints]
                features = [j.feature for j in group.joints]
                self._joint_groups.append(
                    JointGroupConfig(
                        name=group.name,
                        command_topic=group.command_topic,
                        joints_ros=joints_ros,
                        features=features,
                        max_joint_delta=group.max_joint_delta,
                    )
                )
                for ros_name, feature in zip(joints_ros, features):
                    self._joint_features.append(feature)
                    self._joint_feature_to_ros[feature] = ros_name

        if desc.mobile_base and active_mobile_base:
            self._odom_topic = desc.mobile_base.odom_topic
            self._mobile_base_cmd_topic = desc.mobile_base.command_topic
            self._mobile_base_features = desc.mobile_base.features
            self._max_vel_x = desc.mobile_base.max_vel_x
            self._max_vel_y = desc.mobile_base.max_vel_y
            self._max_vel_theta = desc.mobile_base.max_vel_theta
            self._max_vel_z = desc.mobile_base.max_vel_z
            self._base_linear_deadband = desc.mobile_base.linear_deadband
            self._base_angular_deadband = desc.mobile_base.angular_deadband
        else:
            self._odom_topic = ''
            self._mobile_base_cmd_topic = ''
            self._mobile_base_features = []
            self._max_vel_x = 0.0
            self._max_vel_y = 0.0
            self._max_vel_theta = 0.0
            self._max_vel_z = 0.0
            self._base_linear_deadband = 0.0
            self._base_angular_deadband = 0.0

        self._relative_exclude_features = desc.relative_exclude_features(
            active_groups=active_groups_list,
            active_mobile_base=active_mobile_base,
        )
        # A remapped hand stays absolute like its own group: the model's gripper feature instead.
        for r in self._remaps:
            grp = next(g for g in desc.groups if g.name == r.group)
            own = {j.feature for j in grp.joints}
            if own & set(self._relative_exclude_features):
                self._relative_exclude_features = [
                    f for f in self._relative_exclude_features if f not in own] + [r.feature]

        self._camera_names = []
        self._camera_topics = {}
        self._camera_encodings = {}
        self._camera_compressed = {}

        for cam in desc.sensors.get('cameras', []):
            if cam.name in active_cameras_list:
                self._camera_names.append(cam.name)
                if cam.compressed and cam.compressed_topic:
                    self._camera_topics[cam.name] = cam.compressed_topic
                    self._camera_compressed[cam.name] = True
                else:
                    self._camera_topics[cam.name] = cam.raw_topic
                    self._camera_compressed[cam.name] = False
                self._camera_encodings[cam.name] = cam.encoding if cam.encoding else 'rgb8'

    def _configure_ee_control(self, desc, active_groups_list: List[str]) -> None:
        """Resolve EE-servo wiring for model.action_space=='ee'; no-op in joint mode."""
        self._ee_control: List[Any] = []
        self._ee_features: List[str] = []
        self._ee_state_specs: List[tuple] = []
        if self._action_space != 'ee':
            return
        self._ee_control, self._ee_features, self._ee_state_specs = resolve_ee_control(
            desc, active_groups_list, self._ee_rotation,
        )

    def _load_scene_baselines(self) -> None:
        """
        Read world name and rest heights from the task of the world_reset YAML.

        Sharing that scene with world_reset_node keeps the lift/fall baselines
        pinned to the same poses the reset teleports to. Required whenever
        episode logging runs against Gazebo: a guessed baseline silently
        mis-scores lift-success and fall termination for every episode.
        """
        # Placeholders only: any run that actually scores lifts overwrites
        # these from the scene YAML or raises below.
        self._log_world_name = ''
        self._log_tracked_z = 0.0
        self._log_robot_spawn_z = 0.0

        # Baselines are read from simulator poses, so they only matter for a
        # logged sim run; a real-robot or logging-off run needs no scene.
        scoring_required = self._logging_enabled and self._sim_enabled
        self._log_scene_uris = {}  # task model -> uri (Isaac reads a model's rigid body)

        path = str(self.get_parameter('logging.scene_config').value)
        if not path or not os.path.isfile(path):
            if scoring_required:
                raise RuntimeError(
                    'logging.enabled=true with use_sim_time=true but '
                    'logging.scene_config is {} -- refusing to score episodes '
                    'against a guessed lift baseline. Point it at the '
                    'world_reset scene YAML used for this run.'.format(
                        'unset' if not path else '{!r} (not found)'.format(path)
                    )
                )
            return

        import yaml
        from sobits_sim_worlds.scene import spec as scene_spec
        with open(path, 'r') as f:
            params = (yaml.safe_load(f) or {}).get('/**', {}).get(
                'ros__parameters', {})
        # The world_reset YAML names its task (sobits_sim_worlds
        # config/tasks or <package>/<name>, ADR 0003).
        task_name = str(params.get('world_reset', {}).get('task') or '')
        if not task_name:
            if scoring_required:
                raise RuntimeError(
                    '{} has no world_reset.task -- cannot derive '
                    'lift/fall baselines.'.format(
                        os.path.basename(path)))
            return
        scene = scene_spec.load(task_name)
        self._log_world_name = scene.world or self._log_world_name
        self._log_scene_uris = scene.uris()
        # On a furniture surface (on_surface: one of several levels, a random
        # spot): the settled pose is the lift baseline.
        self._log_tracked_live = any(
            e['name'] == self._log_tracked_model and e.get('on')
            for e in scene.models + scene.pool)

        for name, attr in (
            (self._log_tracked_model, '_log_tracked_z'),
            (self._log_robot_model, '_log_robot_spawn_z'),
        ):
            pose = scene.model_pose(name) if name else None
            if pose is None:
                if scoring_required and name:
                    raise RuntimeError(
                        'Model {!r} has no pose.z in task {} of {} -- '
                        'cannot derive a lift/fall baseline.'.format(
                            name, scene.name, os.path.basename(path)
                        )
                    )
                continue
            setattr(self, attr, float(pose['z']))

        self.get_logger().info(
            'Logger baselines from {}: world={!r}, {}.z={:.4f}, {}.z={:.4f}'.format(
                os.path.basename(path), self._log_world_name,
                self._log_tracked_model, self._log_tracked_z,
                self._log_robot_model, self._log_robot_spawn_z,
            )
        )

    def _str_list(self, name: str) -> List[str]:
        """Read a string-array parameter, dropping the empty-default sentinel."""
        raw = self.get_parameter(name).get_parameter_value().string_array_value
        return [s for s in raw if s]

    @staticmethod
    def _check_no_deprecated_exclude_ee_poses(old_key_values: List[str]) -> None:
        """Reject a non-empty robot.exclude.ee_poses; pure logic, no Node needed."""
        if old_key_values:
            raise ValueError(
                'robot.exclude.ee_poses was renamed to robot.exclude.ee'
            )

    def _on_set_parameters(self, params: List[Any]) -> Any:
        from rcl_interfaces.msg import SetParametersResult
        for p in params:
            if p.name == 'runtime.chunk_size_threshold':
                self._chunk_size_threshold = float(min(max(p.value, 0.0), 1.0))
                self._inference_engine.chunk_size_threshold = self._chunk_size_threshold
                self.get_logger().info(
                    'chunk_size_threshold → {}'.format(self._chunk_size_threshold)
                )
            elif p.name == 'runtime.aggregate_fn_name':
                self._aggregate_fn_name = str(p.value)
                self._chunk_buffer._aggregate_fn_name = self._aggregate_fn_name
                self.get_logger().info('aggregate_fn_name → {}'.format(self._aggregate_fn_name))
            elif p.name == 'runtime.async_enabled':
                self._async_enabled = bool(p.value)
                self._inference_engine.async_enabled = self._async_enabled
                self.get_logger().info('async_enabled → {}'.format(self._async_enabled))
            elif p.name == 'runtime.control_hz':
                hz = float(max(p.value, 1.0))
                self._control_hz = hz
                period_ns = int((1.0 / (hz * self._action_interpolation_multiplier)) * 1e9)
                self._control_timer.timer_period_ns = period_ns
                self._step_duration = Duration(sec=0, nanosec=period_ns)
                self._action_executor.step_duration = self._step_duration
                self._inference_engine.control_hz = hz
                self.get_logger().info('control_hz → {}'.format(hz))
            elif p.name == 'runtime.actions_per_chunk':
                self._actions_per_chunk = max(int(p.value), 1)
                self._inference_engine.actions_per_chunk = self._actions_per_chunk
                self.get_logger().info('actions_per_chunk → {}'.format(self._actions_per_chunk))
            elif p.name == 'runtime.single_step_mode':
                self._single_step_mode = bool(p.value)
                self._inference_engine.single_step_mode = self._single_step_mode
                self.get_logger().info('single_step_mode → {}'.format(self._single_step_mode))
            elif p.name == 'runtime.action_interpolation_multiplier':
                mult = max(int(p.value), 1)
                self._action_interpolation_multiplier = mult
                self._interpolator.multiplier = mult
                self._interpolator.reset()
                period_ns = int((1.0 / (self._control_hz * mult)) * 1e9)
                self._control_timer.timer_period_ns = period_ns
                self._step_duration = Duration(sec=0, nanosec=period_ns)
                self._action_executor.step_duration = self._step_duration
                self.get_logger().info('action_interpolation_multiplier → {}'.format(mult))
            elif p.name == 'logging.enabled':
                self._logging_enabled = bool(p.value)
                self._episode_logger.enabled = self._logging_enabled
                self.get_logger().info('logging.enabled → {}'.format(self._logging_enabled))
            elif p.name == 'task.common.tilt_threshold_deg':
                import math as _math
                self._log_tilt_deg = float(p.value)
                self._episode_logger._tilt_rad = _math.radians(self._log_tilt_deg)
                self.get_logger().info(
                    'task.common.tilt_threshold_deg → {}'.format(self._log_tilt_deg)
                )
            elif p.name == 'task.common.episode_timeout_s':
                self._episode_timeout_s = float(p.value)
                self._episode_logger._episode_timeout_s = self._episode_timeout_s
                self.get_logger().info(
                    'task.common.episode_timeout_s → {}'.format(self._episode_timeout_s)
                )
            elif p.name == 'task.{}.lift_success_m'.format(self._task_mode):
                self._lift_success_m = float(p.value)
                self._episode_logger._lift_success_m = self._lift_success_m
                self.get_logger().info(
                    'task.{}.lift_success_m → {}'.format(self._task_mode, self._lift_success_m)
                )
            elif p.name == 'task.common.success_settle_s':
                self._success_settle_s = float(p.value)
                self._episode_logger._success_settle_s = self._success_settle_s
                self.get_logger().info(
                    'task.common.success_settle_s → {}'.format(self._success_settle_s)
                )
            elif p.name == 'task.common.fall_z_drop_m':
                self._fall_z_drop_m = float(p.value)
                self._episode_logger._fall_z_drop_m = self._fall_z_drop_m
                self.get_logger().info(
                    'task.common.fall_z_drop_m → {}'.format(self._fall_z_drop_m)
                )
        return SetParametersResult(successful=True)

    def _reset_episode_state(self, outcome: Optional[str] = None) -> None:
        """
        Reset all per-episode model state after a stop/world-reset.

        When ``outcome`` is given, ~/episode_done is published by the
        reset thread AFTER the world/pose reset completes — so a listener
        (the experiment runner) knows the system is ready for the next
        PLAY without any time-based settle.
        """
        self._chunk_buffer.clear()
        self._interpolator.reset()
        if hasattr(self._policy, 'reset'):
            self._policy.reset()
        for pipeline in (self._preprocessor, self._postprocessor):
            if pipeline is not None:
                for step in pipeline.steps:
                    if hasattr(step, 'reset'):
                        step.reset()
        with self._lock:
            self._cmd_vector.clear()
        self._obs_builder.clear_prev_ee_pose()
        self._inference_engine.clear_single_step_result()
        if self._servo_targets is not None:
            self._servo_targets.disable_tracking()
        self.get_logger().info('Episode model state reset.')
        Thread(target=self._do_world_reset, args=(outcome,), daemon=True).start()

    @staticmethod
    def _wait_future(future, timeout_s: float) -> bool:
        """Block a worker thread until an rclpy future resolves (executor spins it)."""
        from threading import Event
        done = Event()
        future.add_done_callback(lambda _f: done.set())
        return done.wait(timeout=timeout_s)

    def _do_world_reset(self, outcome: Optional[str] = None) -> None:
        """
        Reset the scene via the shared world_reset_node; blocking.

        Serialized: a second reset landing mid-flight would race the first on
        the same set_pose service and both would report failures.
        """
        with self._reset_lock:
            try:
                self._run_world_reset()
            finally:
                if outcome is not None:
                    self._publish_episode_done(outcome)
                self._status.reset_done()

    def _run_world_reset(self) -> None:
        """Call ResetSimulation (SCOPE_STATE) on the reset node; blocking."""
        if not self._reset_world_client.wait_for_service(timeout_sec=3.0):
            self.get_logger().error(
                'World reset service {!r} unavailable — scene NOT reset.'.format(
                    self._reset_world_service
                )
            )
            return

        # SCOPE_STATE: robot to its reset pose, the reset node's
        # world_reset.task re-drawn.
        req = ResetSimulation.Request(
            scope=ResetSimulation.Request.SCOPE_STATE)
        fut = self._reset_world_client.call_async(req)
        # Must exceed the reset node's own budget (pose call + settle wait +
        # teleports); a shorter timeout here just starts a competing reset.
        if not self._wait_future(fut, timeout_s=self._reset_timeout_s):
            self.get_logger().error(
                'World reset call timed out after {:.0f}s.'.format(
                    self._reset_timeout_s
                )
            )
            return

        result = fut.result()
        if result is None:
            self.get_logger().error('World reset call returned no response.')
            return
        self.get_logger().info(
            'World reset: {} ({})'.format(
                ('OK' if result.result.result == SimResult.RESULT_OK
                 else 'FAIL'),
                result.result.error_message,
            )
        )

    def _on_update_task(
        self,
        request: VlaUpdateTask.Request,
        response: VlaUpdateTask.Response,
    ) -> VlaUpdateTask.Response:
        self._chunk_buffer.clear()
        self._interpolator.reset()
        if hasattr(self._policy, 'reset'):
            self._policy.reset()
        self._task_label = request.label
        self._status.task_set(request.label)
        self._inference_engine.update_task_label(request.label)
        self.get_logger().info('Task label updated to {!r}.'.format(request.label))
        response.success = True
        response.message = 'succeeded'
        return response

    def _do_begin_episode(self) -> None:
        """Run begin_episode's blocking gz pose reads off the callback thread."""
        with self._episode_start_lock:
            self._episode_logger.begin_episode()
            self._inference_engine.update_play_enabled(True)

    def _start_play(self) -> bool:
        """Atomically start PLAY if not already running. Returns True if it started."""
        with self._lock:
            if self._play_enabled:
                return False
            self._cmd_vector = dict(self._obs_builder.state_vector)
            # With safety trigger enabled, start the episode clock on first
            # engagement, not at PLAY — the robot stays frozen till then.
            self._episode_t0 = (
                None if self._safety_enabled else self.get_clock().now()
            )
            self._play_enabled = True
            self._deadman.reset()
        if self._servo_targets is not None and not self._safety_enabled:
            # With a deadman trigger, engagement happens on first press instead
            # (see _publish_next_action) -- PLAY alone must not move the arm.
            self._refresh_and_engage_servo()
        self._status.started(clock_running=not self._safety_enabled)
        Thread(target=self._do_begin_episode, daemon=True).start()
        return True

    def _stop_play(self, outcome: str) -> bool:
        """Atomically stop PLAY if running. Returns True if it stopped."""
        with self._lock:
            if not self._play_enabled:
                return False
            self._play_enabled = False
            self._deadman.reset()
        # Serialize against an in-flight _do_begin_episode so end_episode()
        # cannot land before begin_episode() has opened the episode file.
        with self._episode_start_lock:
            self._episode_logger.end_episode(outcome)
        self._inference_engine.update_play_enabled(False)
        self._status.stopped(outcome)
        self._reset_episode_state(outcome=outcome)
        return True

    def _on_command(
        self,
        request: VlaCommand.Request,
        response: VlaCommand.Response,
    ) -> VlaCommand.Response:
        cmd = request.command
        if cmd == VlaCommand.Request.PLAY:
            if self._start_play():
                self.get_logger().info('VLA execution started via service command PLAY.')
            response.success = True
            response.message = 'PLAY execution enabled'
            response.status = VlaCommand.Response.STATE_PLAYING
        elif cmd == VlaCommand.Request.STOP:
            if self._stop_play('manual_stop'):
                self.get_logger().info('VLA execution stopped via service command STOP.')
            else:
                # Idle STOP resets the world to start pose — the experiment
                # runner issues this before episode 1 to avoid a stale pose.
                self.get_logger().info('STOP while idle → resetting world to start pose.')
                self._status.resetting()
                self._reset_episode_state(outcome='reset')
            response.success = True
            response.message = 'STOP execution disabled'
            response.status = VlaCommand.Response.STATE_STOPPED
        elif cmd == VlaCommand.Request.RESET:
            # _stop_play already resets the world as part of stopping; only
            # trigger a standalone reset when play was not running.
            if self._stop_play('manual_stop'):
                self.get_logger().info('World reset requested via RESET (was playing).')
            else:
                self.get_logger().info('World reset requested via RESET (was idle).')
                self._status.resetting()
                self._reset_episode_state(outcome='reset')
            response.success = True
            response.message = 'World reset triggered'
            response.status = VlaCommand.Response.STATE_STOPPED
        else:
            response.success = False
            response.message = f'Command code {cmd} not supported in deploy stage.'
            self._status.rejected(response.message)
            response.status = (
                VlaCommand.Response.STATE_PLAYING if self._play_enabled
                else VlaCommand.Response.STATE_STOPPED
            )
        return response

    def _on_play(self, msg: Bool) -> None:
        if msg.data:
            if self._start_play():
                self.get_logger().info('VLA execution started via ~/play topic.')
        else:
            if self._stop_play('manual_stop'):
                self.get_logger().info('VLA execution stopped via ~/play topic.')

    def _auto_stop_episode(self, outcome: str) -> None:
        """Terminate the current episode automatically and notify the runner."""
        self.get_logger().info(
            'Episode auto-terminated: {}. Resetting world.'.format(outcome)
        )
        # Stop the base immediately so the robot does not drift during reset.
        if self._base_pub is not None:
            self._base_pub.publish(Twist())
        self._stop_play(outcome)

    def _publish_episode_done(self, outcome: str) -> None:
        self._episode_t0 = None
        msg = String()
        msg.data = outcome
        self._episode_done_pub.publish(msg)

    def _on_task(self, msg: String) -> None:
        label = msg.data.strip()
        if label:
            self._chunk_buffer.clear()
            self._interpolator.reset()
            if hasattr(self._policy, 'reset'):
                self._policy.reset()
            self._task_label = label
            self._status.task_set(label)
            self._inference_engine.update_task_label(label)
            self.get_logger().info('Task label updated to {!r} via ~/task topic.'.format(label))

    def _on_joint_state(self, msg: JointState) -> None:
        by_name = dict(zip(msg.name, msg.position))
        for feature, ros_joint in self._joint_feature_to_ros.items():
            if ros_joint in by_name:
                self._obs_builder.update_joint_state(feature, float(by_name[ros_joint]))
        for r in self._remaps:
            v = r.from_joints(by_name)
            if v is not None:
                self._obs_builder.update_joint_state(r.feature, v)

    def _grip_remaps(self, desc_id: str, desc_args: Dict[str, str]) -> Dict[str, GripRemap]:
        """Read robot.grip_remap.*: the model's gripper features mapped onto this robot's hands."""
        p = 'robot.grip_remap.'
        self.declare_parameter(p + 'groups', [''])
        self.declare_parameter(p + 'features', [''])
        self.declare_parameter(p + 'model_close', [0.0])
        self.declare_parameter(p + 'model_open', [0.0])
        groups = self._str_list(p + 'groups')
        if not groups:
            return {}
        from sobits_robot_descriptor import load
        raw = load(desc_id, args=desc_args)
        return build_remaps(groups, self._str_list(p + 'features'),
                            list(self.get_parameter(p + 'model_close').value),
                            list(self.get_parameter(p + 'model_open').value),
                            {g: raw.group(g).states for g in groups})

    def _on_odom(self, msg: Odometry) -> None:
        if 'x.vel' in self._mobile_base_features:
            self._obs_builder.update_odom('x.vel', float(msg.twist.twist.linear.x))
        if 'y.vel' in self._mobile_base_features:
            self._obs_builder.update_odom('y.vel', float(msg.twist.twist.linear.y))
        if 'z.vel' in self._mobile_base_features:
            self._obs_builder.update_odom('z.vel', float(msg.twist.twist.linear.z))
        if 'theta.vel' in self._mobile_base_features:
            self._obs_builder.update_odom('theta.vel', float(msg.twist.twist.angular.z))

    def _on_image(self, msg: Any, cam_name: str) -> None:
        encoding = self._camera_encodings.get(cam_name, 'rgb8')
        is_compressed = self._camera_compressed.get(cam_name, False)
        # cv_bridge segfaults under this env's NumPy 2; avoid it entirely.
        try:
            image = decode_image_message(msg)
        except Exception as exc:
            image = None
            decode_exc = exc
        else:
            decode_exc = None
        if image is None:
            self.get_logger().warning(
                'Image decode failed for {!r} (encoding={!r}, compressed={}): {}'.format(
                    cam_name, encoding, is_compressed, decode_exc
                ),
                throttle_duration_sec=5.0,
            )
            return
        stamp = getattr(msg, 'header', None)
        stamp = stamp.stamp.sec + stamp.stamp.nanosec * 1e-9 if stamp is not None else 0.0
        self._obs_builder.update_image(cam_name, image, stamp)

    def _on_joy(self, msg: Joy) -> None:
        from time import monotonic
        self._last_joy = msg
        self._last_joy_rx = monotonic()

    def _safety_pressed(self) -> bool:
        """Deadman state; released when stale, missing, or not held."""
        from time import monotonic
        if self._last_joy is None:
            return False
        if monotonic() - self._last_joy_rx > self._safety_joy_timeout_s:
            return False
        idx = self._safety_trigger_index
        try:
            if idx < 0:
                return float(self._last_joy.axes[abs(idx)]) > 0.5
            return int(self._last_joy.buttons[idx]) != 0
        except IndexError:
            return False

    def _on_deadman_released(self) -> None:
        self.get_logger().warning('Safety trigger released — holding commands.')
        if self._servo_targets is not None:
            self._servo_targets.disable_tracking()
        self._status.released()

    def _on_deadman_engaged(self) -> None:
        # Drop actions queued while held so execution resumes on fresh chunks.
        self._chunk_buffer.clear()
        self._interpolator.reset()
        if self._servo_targets is not None:
            self._refresh_and_engage_servo()
        if self._episode_t0 is None:
            # Deferred episode clock: starts at first engagement, not at PLAY.
            self._episode_t0 = self.get_clock().now()
        self.get_logger().info('Safety trigger engaged — resuming with fresh actions.')
        self._status.engaged()

    def _publish_next_action(self) -> None:  # refactor-exempt: control tick, ordered
        if not self._play_enabled:
            if self._base_pub is not None:
                cmd = Twist()
                self._base_pub.publish(cmd)
            return

        # Auto-termination (success/fall/timeout) checked before consuming the
        # queue. Snapshot to a local: the reset thread can null this mid-check.
        episode_t0 = self._episode_t0
        if self._logging_enabled and episode_t0 is not None:
            elapsed = (self.get_clock().now() - episode_t0).nanoseconds * 1e-9
            outcome = self._episode_logger.evaluate_termination(elapsed)
            if outcome is not None:
                self._auto_stop_episode(outcome)
                return

        if self._safety_enabled:
            edge = self._deadman.update(self._safety_pressed())
            if edge is Edge.RELEASED:
                self._on_deadman_released()
            elif edge is Edge.ENGAGED:
                self._on_deadman_engaged()
                return
            if not self._deadman.engaged:
                if self._base_pub is not None:
                    self._base_pub.publish(Twist())
                return

        if self._single_step_mode:
            step = self._inference_engine.pop_single_step_result()
            if step is None:
                self.get_logger().warning(
                    'Single-step inference not ready yet.',
                    throttle_duration_sec=2.0,
                )
                if self._base_pub is not None:
                    cmd = Twist()
                    self._base_pub.publish(cmd)
                return
        else:
            queue_len = self._chunk_buffer.size()
            threshold_len = max(1, int(self._actions_per_chunk * self._chunk_size_threshold))
            if self._async_enabled and queue_len <= threshold_len:
                self._inference_engine.update_play_enabled(True)

            if not self._interpolator.enabled:
                step = self._chunk_buffer.pop()
            else:
                if self._interpolator.needs_new_action():
                    popped = self._chunk_buffer.pop()
                    if popped is not None:
                        self._interpolator.add(popped)
                step = self._interpolator.get()
            if step is None:
                self.get_logger().warning(
                    'Action queue empty. Increase actions_per_chunk or lower control_hz.',
                    throttle_duration_sec=2.0,
                )
                if self._base_pub is not None:
                    cmd = Twist()
                    self._base_pub.publish(cmd)
                return

        if not self._play_enabled:  # stopped (e.g. via the ~/command service) mid-tick
            return
        now = self.get_clock().now().to_msg()
        joint_log, base_log = self._action_executor.execute_action(
            step=step,
            state_vector=self._obs_builder.state_vector,
            cmd_vector=self._cmd_vector,
            now_msg=now,
        )
        self._status.step()
        if self._servo_targets is not None:
            self._publish_servo_step(step, now)

        if self._logging_enabled:
            self._log_step(step, joint_log, base_log)
        self._feed_sent(step)

        self.get_logger().debug('CMD -> {}{}'.format(joint_log, base_log))

    def _feed_sent(self, step) -> None:
        """Visualizer feed: joints as commanded, EE as clamped (else as stepped), base as is."""
        joints = [f for g in self._joint_groups for f in g.features]
        sent = {k: v for k, v in step.items() if not k.startswith('ee.')}
        sent.update({f: self._cmd_vector[f] for f in joints if f in self._cmd_vector})
        if self._servo_targets is not None:
            targets = self._servo_targets.sent_targets()
            if self._odom_targets is not None:  # the visualizer draws in the reference frame
                targets = self._odom_targets.to_reference(targets) or {}
            sent.update(targets)
        else:
            sent.update({k: v for k, v in step.items() if k.startswith('ee.')})
        state = self._obs_builder.state_vector
        self._chunk_feed.publish_sent(sent, {f: state[f] for f in joints if f in state})

    def _publish_servo_step(self, step, now) -> None:
        """Servo targets for one step, their lead bounded by the EE pose measured now."""
        # ee.* in state_vector refresh only on inference snapshots: up to a chunk old in sync mode.
        self._obs_builder.refresh_ee_state(self._tf_buffer)
        self._servo_targets.publish_step(step, now, measured=self._measured_targets())

    def _log_step(self, step, joint_log, base_log) -> None:
        log_joints: Dict[str, float] = {}
        log_joints_measured: Dict[str, float] = {}
        measured_state = self._obs_builder.state_vector
        for group in self._joint_groups:
            for feat in group.features:
                log_joints[feat] = float(self._cmd_vector.get(feat, 0.0))
                log_joints_measured[feat] = float(measured_state.get(feat, 0.0))
        log_base = {
            'x': float(step.get('x.vel', 0.0)) if step else 0.0,
            'y': float(step.get('y.vel', 0.0)) if step else 0.0,
            'theta': float(step.get('theta.vel', 0.0)) if step else 0.0,
        }
        # Logger takes one EE pose (logging.ee_name, else the descriptor's first arm), in the
        # base frame rather than the descriptor's reference_frame (body_lift_link).
        ee = None
        spec = self._logged_ee_spec()
        if spec is not None:
            ee = self._obs_builder.get_ee_pose(
                self._tf_buffer, self._log_ee_frame, spec.source_frame
            )
        self._episode_logger.log_step(
            joints=log_joints,
            base_vel=log_base,
            ee_pose=ee.tolist() if ee is not None else None,
            joints_measured=log_joints_measured,
        )

    def _logged_ee_spec(self):
        """EE pose spec the step log follows: logging.ee_name, else the first arm."""
        if not self._ee_poses:
            return None
        for spec in self._ee_poses:
            if spec.name == self._log_ee_name:
                return spec
        if self._log_ee_name:
            self.get_logger().warn(
                f'logging.ee_name {self._log_ee_name!r} not in the descriptor ee poses '
                f'{[e.name for e in self._ee_poses]} -- logging {self._ee_poses[0].name!r}.',
                throttle_duration_sec=30.0)
        return self._ee_poses[0]


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = LeRobotDeployNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        # On SIGINT (launch teardown) rclpy's signal handler may already have
        # shut down the context; calling shutdown() again raises RCLError.
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
