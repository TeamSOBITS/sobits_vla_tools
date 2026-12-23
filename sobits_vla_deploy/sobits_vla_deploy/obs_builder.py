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

from threading import Lock
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
from sobits_vla_common.geometry import unwrap_rpy
from sobits_vla_common.robot_descriptor import (
    BASE_KEY_ALIASES, EE_ROTATION_AXES, EE_ROTATION_DEFAULT,
)
try:
    import torch
except ImportError:  # fake_policy dry run: only reached on the lerobot path
    torch = None

try:
    from sobits_vla_common.lerobot_adapter import build_dataset_frame, hw_to_dataset_features

    _LEROBOT_AVAILABLE = True
except ImportError:
    _LEROBOT_AVAILABLE = False


class ObsBuilder:
    def __init__(
        self,
        joint_features: List[str],
        mobile_base_features: List[str],
        camera_names: List[str],
        ee_state_specs: Optional[List[Tuple[str, str, str]]] = None,
        ee_rotation: str = EE_ROTATION_DEFAULT,
    ):
        self.joint_features = joint_features
        self.mobile_base_features = mobile_base_features
        self.camera_names = camera_names
        # (name, source_frame, target_frame), e.g. ('left', 'hand_left_end_effector_link',
        # 'body_lift_link') -- drives the ee.{name}.* action-space state channels.
        self.ee_state_specs = list(ee_state_specs or [])
        if ee_rotation not in ('rotvec', 'rpy'):
            raise ValueError(
                f'ObsBuilder: ee_rotation must be rotvec or rpy, got {ee_rotation!r}')
        self.ee_rotation = ee_rotation
        self._ee_axes = EE_ROTATION_AXES[ee_rotation]

        self.lock = Lock()
        self.state_vector: Dict[str, float] = {
            feature: 0.0 for feature in self.joint_features
        }
        for feat in self.mobile_base_features:
            self.state_vector[feat] = 0.0
        for name, _source_frame, _target_frame in self.ee_state_specs:
            for ax in self._ee_axes:
                self.state_vector[f'ee.{name}.{ax}'] = 0.0

        self.images: Dict[str, Optional[np.ndarray]] = {
            cam_name: None for cam_name in self.camera_names
        }
        # Capture time (header stamp, seconds) of each image in self.images; 0.0 = unknown.
        self.image_stamps: Dict[str, float] = {cam_name: 0.0 for cam_name in self.camera_names}
        self.obs_features = None
        # Prev pose of the ee.{name}.* state channels, used only to unwrap rpy.
        self._prev_ee_state_pose: Dict[str, np.ndarray] = {}
        # Set (1 / dataset fps) for a relative-state model: each frame then carries
        # observation.pose.<name>.relative = inv(T(t - period)) . T(t) from TF.
        self.relative_pose_period: Optional[float] = None

        self._BASE_KEY_ALIASES: Dict[str, str] = dict(BASE_KEY_ALIASES)

    def update_joint_state(self, feature: str, value: float):
        with self.lock:
            if feature in self.state_vector:
                self.state_vector[feature] = value

    def update_odom(self, feature: str, value: float):
        with self.lock:
            if feature in self.state_vector:
                self.state_vector[feature] = value

    def update_image(self, cam_name: str, image: np.ndarray, stamp: float = 0.0):
        with self.lock:
            self.images[cam_name] = image
            self.image_stamps[cam_name] = float(stamp)

    def snapshot_stamps(self) -> Dict[str, float]:
        """Return each camera's capture time (seconds, 0.0 when the message had none)."""
        with self.lock:
            return dict(self.image_stamps)

    def clear_prev_ee_pose(self):
        with self.lock:
            self._prev_ee_state_pose = {}

    def snapshot_raw(self) -> Tuple[Dict[str, Optional[np.ndarray]], Dict[str, float]]:
        """Return the newest images (same arrays, so a repeat is visible) and state, unframed."""
        with self.lock:
            return dict(self.images), dict(self.state_vector)

    def get_ee_pose(
        self, tf_buffer, base_frame, target_frame
    ) -> Optional[np.ndarray]:
        """Return EE pose as [x, y, z, roll, pitch, yaw] in base_frame."""
        import rclpy.duration
        import rclpy.time

        try:
            t = tf_buffer.lookup_transform(
                base_frame,
                target_frame,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.05),
            )
            tx = t.transform.translation
            q = t.transform.rotation
            try:
                from scipy.spatial.transform import Rotation as _R

                rpy = _R.from_quat([q.x, q.y, q.z, q.w]).as_euler('xyz')
            except ImportError:
                from sobits_vla_common.geometry import quat_to_rpy

                rpy = quat_to_rpy(q.x, q.y, q.z, q.w)
            return np.array(
                [tx.x, tx.y, tx.z, rpy[0], rpy[1], rpy[2]], dtype=np.float32
            )
        except Exception:
            return None

    # Deprecated alias, remove after one release; use get_ee_pose directly.
    _get_ee_pose = get_ee_pose

    def _lookup_pose7(
        self, tf_buffer, base_frame, target_frame, stamp_ns: Optional[int],
    ) -> Optional[Tuple[np.ndarray, int]]:
        """Return ([x, y, z, qx, qy, qz, qw], stamp ns) at stamp_ns (None = newest), or None."""
        import rclpy.duration
        import rclpy.time

        when = rclpy.time.Time() if stamp_ns is None else rclpy.time.Time(nanoseconds=stamp_ns)
        try:
            t = tf_buffer.lookup_transform(
                base_frame, target_frame, when,
                timeout=rclpy.duration.Duration(seconds=0.05))
        except Exception:
            return None
        tx, q = t.transform.translation, t.transform.rotation
        st = t.header.stamp
        return (np.array([tx.x, tx.y, tx.z, q.x, q.y, q.z, q.w], dtype=np.float64),
                int(st.sec) * 1_000_000_000 + int(st.nanosec))

    def _read_relative_pose_records(self, tf_buffer) -> Optional[Dict[str, np.ndarray]]:
        """inv(T(t - period)) . T(t) per EE at the newest TF stamp t; None if a lookup fails."""
        from sobits_vla_common.ee_relative import relative_pose7

        period_ns = int(round(float(self.relative_pose_period) * 1e9))
        records = {}
        for name, source_frame, target_frame in self.ee_state_specs:
            cur = self._lookup_pose7(tf_buffer, target_frame, source_frame, None)
            if cur is None:
                return None
            prev = self._lookup_pose7(tf_buffer, target_frame, source_frame, cur[1] - period_ns)
            if prev is None:
                return None
            records[name] = relative_pose7(
                torch.from_numpy(prev[0]), torch.from_numpy(cur[0])).numpy().astype(np.float32)
        return records

    def refresh_ee_state(self, tf_buffer) -> bool:
        """
        One-shot TF refresh of the ee.{name}.* state channels.

        Snapshots only run while PLAY is enabled, so the engage path calls
        this first -- otherwise the very first engage would seed zeros.
        """
        poses = self._read_ee_state_poses(tf_buffer)
        if poses is None:
            return False
        with self.lock:
            self._apply_ee_state_poses(poses)
        return True

    def _read_ee_state_poses(self, tf_buffer) -> Optional[Dict[str, np.ndarray]]:
        """
        Look up each configured arm's EE pose via TF (unlocked -- may block).

        Returns None if any lookup fails, so the caller can drop the whole
        observation frame (a zero-filled EE state would poison inference),
        mirroring the missing-image guard.
        """
        poses = {}
        for name, source_frame, target_frame in self.ee_state_specs:
            pose = self.get_ee_pose(tf_buffer, target_frame, source_frame)
            if pose is None:
                return None
            poses[name] = pose
        return poses

    def _apply_ee_state_poses(self, poses: Dict[str, np.ndarray]) -> None:
        """Write ee.{name}.* into state_vector; rpy is unwrapped against its own prev."""
        for name, pose in poses.items():
            if self.ee_rotation == 'rotvec':
                from scipy.spatial.transform import Rotation

                rv = Rotation.from_euler('xyz', pose[3:6]).as_rotvec()
                for ax, value in zip(self._ee_axes, (pose[0], pose[1], pose[2], *rv)):
                    self.state_vector[f'ee.{name}.{ax}'] = float(value)
                continue
            prev = self._prev_ee_state_pose.get(name)
            roll, pitch, yaw = pose[3], pose[4], pose[5]
            if prev is not None:
                roll, pitch, yaw = unwrap_rpy((roll, pitch, yaw), tuple(prev[3:6]))
            for ax, value in zip(self._ee_axes, (pose[0], pose[1], pose[2], roll, pitch, yaw)):
                self.state_vector[f'ee.{name}.{ax}'] = float(value)
            self._prev_ee_state_pose[name] = np.array(
                [pose[0], pose[1], pose[2], roll, pitch, yaw], dtype=np.float32
            )

    def snapshot_observation(  # refactor-exempt: one atomic snapshot under the lock
        self,
        tf_buffer,
        expected_state_dim: Optional[int],
        model_action_feature_names: Optional[List[str]],
    ) -> Optional[Dict[str, Any]]:
        ee_state_poses = None
        if self.ee_state_specs:
            ee_state_poses = self._read_ee_state_poses(tf_buffer)
            if ee_state_poses is None:
                return None
        pose_records = None
        if self.relative_pose_period and self.ee_state_specs:
            pose_records = self._read_relative_pose_records(tf_buffer)
            if pose_records is None:
                return None

        with self.lock:
            if any(self.images[c] is None for c in self.camera_names):
                return None
            if ee_state_poses is not None:
                self._apply_ee_state_poses(ee_state_poses)
            obs = dict(self.state_vector)
            for cam_name, image in self.images.items():
                obs[cam_name] = image.copy()

        if self.obs_features is None and _LEROBOT_AVAILABLE:
            hw_features: Dict[str, Any] = {
                feature: float for feature in self.joint_features
            }
            for base_feat in self.mobile_base_features:
                hw_features[base_feat] = float
            for name, _src, _tgt in self.ee_state_specs:
                for ax in self._ee_axes:
                    hw_features[f'ee.{name}.{ax}'] = float
            for cam_name in self.camera_names:
                img = obs[cam_name]
                hw_features[cam_name] = img.shape
            self.obs_features = hw_to_dataset_features(
                hw_features, 'observation'
            )

        if not _LEROBOT_AVAILABLE or self.obs_features is None:
            return obs

        frame = build_dataset_frame(self.obs_features, obs, 'observation')
        for name, record in (pose_records or {}).items():
            frame[f'observation.pose.{name}.relative'] = record

        state_dim = (
            frame['observation.state'].shape[-1]
            if 'observation.state' in frame
            and hasattr(frame['observation.state'], 'shape')
            else len(self.joint_features) + len(self.mobile_base_features)
        )
        frame['observation.state.is_fresh'] = np.ones(
            state_dim, dtype=np.float32
        )

        expected_dim = expected_state_dim
        if expected_dim is None and model_action_feature_names is not None:
            expected_dim = len(model_action_feature_names)

        if expected_dim is not None and 'observation.state' in frame:
            state_arr = frame['observation.state']
            current_dim = (
                state_arr.shape[-1]
                if hasattr(state_arr, 'shape')
                else len(state_arr)
            )
            if (
                model_action_feature_names is not None
                or current_dim != expected_dim
            ):
                ee_state_features = [
                    f'ee.{name}.{ax}'
                    for name, _src, _tgt in self.ee_state_specs
                    for ax in self._ee_axes
                ]
                yaml_index = {
                    name: idx
                    for idx, name in enumerate(
                        self.joint_features + self.mobile_base_features + ee_state_features
                    )
                }
                state_tensor = (
                    torch.from_numpy(state_arr)
                    if isinstance(state_arr, np.ndarray)
                    else torch.tensor(state_arr, dtype=torch.float32)
                )
                padded = torch.zeros(expected_dim, dtype=state_tensor.dtype)
                if model_action_feature_names is not None:
                    for i, name in enumerate(model_action_feature_names):
                        if i >= expected_dim:
                            break
                        resolved = name
                        if resolved not in yaml_index:
                            aliased = self._BASE_KEY_ALIASES.get(name)
                            if aliased and aliased in yaml_index:
                                resolved = aliased

                        if resolved in yaml_index:
                            padded[i] = state_tensor[yaml_index[resolved]]
                else:
                    copy_len = min(current_dim, expected_dim)
                    padded[:copy_len] = state_tensor[:copy_len]
                frame['observation.state'] = padded.numpy()

        return frame
