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
# refactor-exempt: file over 600 lines; chunk queue, RTC prefix and inference thread share state

from collections import deque
import math
from threading import Condition, Lock, Thread
from time import monotonic
from typing import Any, Dict, List, Optional

import numpy as np
from sobits_vla_common.robot_descriptor import BASE_KEY_ALIASES
try:
    import torch
except ImportError:  # fake_policy dry run runs without torch
    torch = None

try:
    from sobits_vla_common.lerobot_adapter import predict_action, prepare_observation_for_inference

    _LEROBOT_AVAILABLE = True
except ImportError:
    _LEROBOT_AVAILABLE = False

# Recent RTC latencies kept for the delay forecast (paper Alg. 1: max over a bounded buffer).
LATENCY_WINDOW = 20

_TENSOR_TYPES = (torch.Tensor,) if torch is not None else ()
# _predict_actions default: no caller-captured RTC prefix, read the buffer.
_UNSET = object()


class InferenceEngine:
    def __init__(
        self,
        policy: Any,
        model_device: str,
        model_use_amp: bool,
        control_hz: float,
        actions_per_chunk: int,
        chunk_size_threshold: float,
        async_enabled: bool,
        single_step_mode: bool,
        rtc_enabled: bool,
        rtc_inference_delay: int,
        preprocessor: Optional[Any],
        postprocessor: Optional[Any],
        expected_state_dim: Optional[int],
        model_action_feature_names: Optional[List[str]],
        model_use_relative_actions: bool,
        joint_features: List[str],
        mobile_base_features: List[str],
        relative_exclude_features: Optional[List[str]] = None,
        ee_features: Optional[List[str]] = None,
        logger=None,
        predict_fn=None,
        on_chunk=None, refill_due_fn=None, chunk_feed=None, anchor_fn=None,
    ):
        self.policy = policy
        self.predict_fn = predict_fn
        self.on_chunk = on_chunk
        # Optional ChunkFeed: every merged chunk, stamped at its observation, for the visualizer.
        self.chunk_feed = chunk_feed
        # Called at each observation: returns the converter of the chunk that comes from it.
        self.anchor_fn = anchor_fn
        # (rows executed since the chunk took over, rows left) -> ask now; replaces the threshold.
        self.refill_due_fn = refill_due_fn
        self.model_device = model_device
        self.model_use_amp = model_use_amp
        self.control_hz = control_hz
        self.actions_per_chunk = actions_per_chunk
        self.chunk_size_threshold = chunk_size_threshold
        self.async_enabled = async_enabled
        self.single_step_mode = single_step_mode
        self.rtc_enabled = rtc_enabled
        self.rtc_inference_delay = rtc_inference_delay
        self.preprocessor = preprocessor
        self.postprocessor = postprocessor
        self.expected_state_dim = expected_state_dim
        self.model_action_feature_names = model_action_feature_names
        self.model_use_relative_actions = model_use_relative_actions
        self.joint_features = joint_features
        self.mobile_base_features = mobile_base_features
        self.relative_exclude_features = set(relative_exclude_features or [])
        self.ee_features = list(ee_features or [])
        self.logger = logger

        self.task_label = ''
        self.play_enabled = False
        self.shutdown_inference = False

        self.inference_cond = Condition()
        self.single_step_result: Optional[Dict[str, float]] = None
        self.single_step_lock = Lock()
        # Bumped on every play toggle so results from a prior session's
        # in-flight predict (e.g. raced by a STOP+reset) get discarded.
        self.session_gen = 0

        # Own deque: LeRobot's LatencyTracker.max() is all-time, so one warm-up call pinned it.
        self.latency_tracker = deque(
            [self.rtc_inference_delay / max(self.control_hz, 1.0)], maxlen=LATENCY_WINDOW,
        ) if self.rtc_enabled else None

        self._BASE_KEY_ALIASES: Dict[str, str] = dict(BASE_KEY_ALIASES)

    def _notify_chunk(self) -> None:
        if self.on_chunk is not None:
            self.on_chunk()

    def log_info(self, msg: str):
        if self.logger:
            self.logger.info(msg)
        else:
            print(f'[INFO] {msg}')

    def log_debug(self, msg: str):
        if self.logger:
            self.logger.debug(msg)

    def log_warn(self, msg: str):
        if self.logger:
            self.logger.warning(msg)
        else:
            print(f'[WARN] {msg}')

    def log_error(self, msg: str):
        if self.logger:
            self.logger.error(msg)
        else:
            print(f'[ERROR] {msg}')

    def update_task_label(self, label: str):
        self.task_label = label
        if hasattr(self.policy, 'update_task_label'):  # DreamPolicy: prompt + new episode
            self.policy.update_task_label(label)

    def update_play_enabled(self, enabled: bool):
        with self.inference_cond:
            # Bump only on a real transition: refill calls this every tick, and
            # unconditional bumping livelocked (100ms tick < ~130ms inference).
            if enabled != self.play_enabled:
                self.session_gen += 1
            self.play_enabled = enabled
            self.inference_cond.notify_all()

    def get_single_step_result(self) -> Optional[Dict[str, float]]:
        with self.single_step_lock:
            return self.single_step_result

    def clear_single_step_result(self):
        with self.single_step_lock:
            self.single_step_result = None

    def pop_single_step_result(self) -> Optional[Dict[str, float]]:
        """Atomically get-and-clear so a result can't be cleared unexecuted."""
        with self.single_step_lock:
            result = self.single_step_result
            self.single_step_result = None
            return result

    def start(
        self,
        obs_builder,
        chunk_buffer,
        tf_buffer,
    ):
        self.chunk_buffer = chunk_buffer
        self.thread = Thread(
            target=self._inference_worker,
            args=(
                obs_builder,
                chunk_buffer,
                tf_buffer,
            ),
            daemon=True,
        )
        self.thread.start()

    def stop(self):
        self.shutdown_inference = True
        with self.inference_cond:
            self.inference_cond.notify_all()
        if hasattr(self, 'thread') and self.thread.is_alive():
            self.thread.join(timeout=2.0)

    def _anchor(self):
        """Chunk converter for an observation taken now; None = not available yet."""
        return (lambda steps: steps) if self.anchor_fn is None else self.anchor_fn()

    def _inference_worker(  # refactor-exempt: worker loop
        self,
        obs_builder,
        chunk_buffer,
        tf_buffer,
    ) -> None:
        import rclpy

        if self.single_step_mode:
            while rclpy.ok() and not self.shutdown_inference:
                with self.inference_cond:
                    if not self.play_enabled:
                        self.inference_cond.wait(timeout=0.5)
                        continue
                    gen = self.session_gen

                to_targets = self._anchor()
                obs_frame = obs_builder.snapshot_observation(
                    tf_buffer,
                    self.expected_state_dim,
                    self.model_action_feature_names,
                )
                if obs_frame is None or to_targets is None:
                    with self.inference_cond:
                        self.inference_cond.wait(timeout=0.05)
                    continue

                try:
                    steps, _raw_model, _delay = self._predict_actions(
                        obs_frame, obs_builder.state_vector
                    )
                except Exception as exc:
                    import traceback as _tb

                    self.log_error(
                        'Inference error: {}. Retrying.\n{}'.format(
                            exc, _tb.format_exc()
                        )
                    )
                    continue

                if steps:
                    with self.inference_cond:
                        if gen != self.session_gen:
                            self.log_info('Discarding stale single-step result from a '
                                          'previous play session.')
                            continue
                    with self.single_step_lock:
                        self.single_step_result = to_targets(steps[:1])[0]
                    self._notify_chunk()
            return

        while rclpy.ok() and not self.shutdown_inference:
            with self.inference_cond:
                play = self.play_enabled
                queue_len = chunk_buffer.size()
                threshold_len = max(
                    1, int(self.actions_per_chunk * self.chunk_size_threshold)
                )
                need_infer = play and (
                    (self.async_enabled and queue_len <= threshold_len)
                    or (not self.async_enabled and queue_len == 0)
                )
                if play and self.refill_due_fn is not None:
                    need_infer = self.refill_due_fn(chunk_buffer.executed(), queue_len)
                gen = self.session_gen
                if not need_infer:
                    # Pops do not notify: re-check every 50 ms (a row at 20 Hz), not 0.5 s late.
                    self.inference_cond.wait(timeout=0.05 if play else 0.5)
                    continue

            # Queue length and RTC prefix from one lock, aligned with the obs below.
            q_len_at_obs, rtc_prefix = chunk_buffer.left_over_snapshot()
            obs_ns = self.chunk_feed.stamp_ns() if self.chunk_feed is not None else 0
            to_targets = self._anchor()
            obs_frame = obs_builder.snapshot_observation(
                tf_buffer,
                self.expected_state_dim,
                self.model_action_feature_names,
            )
            obs_state = dict(obs_builder.state_vector) if self.chunk_feed is not None else None
            if obs_frame is None or to_targets is None:
                with self.inference_cond:
                    self.inference_cond.wait(timeout=0.1)
                continue

            try:
                chunk, raw_model_chunk, used_delay = self._predict_actions(
                    obs_frame, obs_builder.state_vector, rtc_prefix=rtc_prefix
                )
            except Exception as exc:
                import traceback as _tb

                self.log_error(
                    'Inference error: {}. Retrying.\n{}'.format(
                        exc, _tb.format_exc()
                    )
                )
                with self.inference_cond:
                    self.inference_cond.wait(timeout=1.0)
                continue

            if chunk:
                with self.inference_cond:
                    if gen != self.session_gen:
                        self.log_info('Discarding stale chunk from a previous play '
                                      'session (episode was reset mid-inference).')
                        continue
                targets = to_targets(chunk)
                if self.rtc_enabled:
                    # used_delay is only the guidance forecast; drop what actually ran.
                    executed = chunk_buffer.replace_executed(
                        raw_model_chunk, targets, q_len_at_obs)
                    self.log_info(f'RTC swap: executed {executed} steps, forecast {used_delay}')
                else:
                    executed = max(0, q_len_at_obs - chunk_buffer.size())
                    chunk_buffer.merge_aligned(targets, q_len_at_obs)
                if self.chunk_feed is not None:
                    self.chunk_feed.publish(chunk, obs_ns, executed, obs_state)
                self._notify_chunk()

    # refactor-exempt: inference hot path kept linear for latency
    def _predict_actions(self, obs_frame: Dict[str, Any], state_vector: Dict[str, float],
                         rtc_prefix: Any = _UNSET):
        if self.predict_fn is not None:
            return self.predict_fn(obs_frame, state_vector)
        device = torch.device(self.model_device)
        model_dtype = next(self.policy.parameters()).dtype

        def _to_device(v: Any) -> Any:
            if isinstance(v, torch.Tensor):
                return v.to(device=device, dtype=model_dtype)
            if isinstance(v, np.ndarray):
                t = torch.from_numpy(v.copy())
                return t.to(device=device, dtype=model_dtype)
            return v

        steps = []
        manually_add_delta = False
        rtc_raw_model_chunk = None
        inference_delay: int = self.rtc_inference_delay

        if self.rtc_enabled and hasattr(self.policy, 'predict_action_chunk'):
            obs_numpy: Dict[str, Any] = {}
            for k, v in obs_frame.items():
                if isinstance(v, torch.Tensor):
                    obs_numpy[k] = v.detach().cpu().numpy()
                else:
                    obs_numpy[k] = v
            try:
                time_per_step = 1.0 / max(self.control_hz, 1.0)
                max_latency = max(self.latency_tracker or [0.0])
                dynamic_delay = math.ceil(max_latency / time_per_step)
                inference_delay = max(self.rtc_inference_delay, dynamic_delay)

                prev_left_over = (self.chunk_buffer.left_over(inference_delay)
                                  if rtc_prefix is _UNSET else rtc_prefix)
                if prev_left_over is not None:
                    prev_left_over = prev_left_over.to(device=device)
                t0 = monotonic()
                with torch.no_grad():
                    obs_tensor = prepare_observation_for_inference(
                        obs_numpy,
                        device,
                        task=self.task_label or None,
                    )
                    rel_steps = self._relative_rtc_steps()
                    state_old = rel_steps[0].get_cached_state() if rel_steps else None
                    state_old = state_old.clone() if state_old is not None else None
                    if self.preprocessor is not None:
                        obs_tensor = self.preprocessor(obs_tensor)
                    if rel_steps and prev_left_over is not None and state_old is not None:
                        prev_left_over = self._reanchor_rtc_prefix(
                            prev_left_over, state_old, rel_steps).to(device=device)
                    raw_chunk = self.policy.predict_action_chunk(
                        obs_tensor,
                        inference_delay=inference_delay,
                        prev_chunk_left_over=prev_left_over,
                    )
                    rtc_raw_model_chunk = (
                        raw_chunk[0].cpu()
                        if raw_chunk.dim() == 3
                        else raw_chunk.cpu()
                    )
                    if self.postprocessor is not None:
                        raw_chunk = self.postprocessor(raw_chunk)
                elapsed = monotonic() - t0

                if self.latency_tracker is not None:
                    self.latency_tracker.append(elapsed)

                if elapsed > 0.2:
                    self.log_warn(
                        'RTC inference {:.0f}ms (delay={}) > 200ms threshold.'.format(
                            elapsed * 1000, inference_delay
                        )
                    )
                steps = self._to_action_steps(raw_chunk)
                if steps:
                    manually_add_delta = self.model_use_relative_actions
            except Exception as exc:
                self.log_warn(
                    'RTC chunk inference failed, falling back: {}'.format(exc)
                )
                rtc_raw_model_chunk = None

        if not steps:
            if _LEROBOT_AVAILABLE and self.preprocessor is not None:
                obs_numpy: Dict[str, Any] = {}
                for k, v in obs_frame.items():
                    if isinstance(v, torch.Tensor):
                        obs_numpy[k] = v.detach().cpu().numpy()
                    else:
                        obs_numpy[k] = v
                t0 = monotonic()
                if hasattr(self.policy, 'predict_action_chunk'):
                    with torch.inference_mode():
                        obs_tensor = prepare_observation_for_inference(
                            obs_numpy,
                            device,
                            task=self.task_label or None,
                        )
                        obs_tensor = self.preprocessor(obs_tensor)
                        raw_chunk = self.policy.predict_action_chunk(obs_tensor)
                        if self.postprocessor is not None:
                            raw_chunk = self.postprocessor(raw_chunk)
                    elapsed = monotonic() - t0
                    if elapsed > 0.2:
                        self.log_warn(
                            'Chunk Inference {:.0f}ms > 200ms threshold.'.format(
                                elapsed * 1000
                            )
                        )
                    steps = self._to_action_steps(raw_chunk)
                    if steps:
                        manually_add_delta = self.model_use_relative_actions
                else:
                    with torch.inference_mode():
                        raw_action = predict_action(
                            obs_numpy,
                            self.policy,
                            device,
                            self.preprocessor,
                            self.postprocessor,
                            self.model_use_amp,
                            task=self.task_label or None,
                        )
                    elapsed = monotonic() - t0
                    if elapsed > 0.2:
                        self.log_warn(
                            'Inference {:.0f}ms > 200ms threshold.'.format(
                                elapsed * 1000
                            )
                        )
                    steps = self._to_action_steps(raw_action)
                    if steps:
                        manually_add_delta = self.model_use_relative_actions
            else:
                obs_tensor = {k: _to_device(v) for k, v in obs_frame.items()}
                with torch.inference_mode():
                    raw_action = self.policy.select_action(obs_tensor)
                steps = self._to_action_steps(raw_action)
                if steps:
                    manually_add_delta = self.model_use_relative_actions

        if steps and len(steps) > self.actions_per_chunk:
            steps = steps[: self.actions_per_chunk]

        if manually_add_delta and steps:
            self._apply_manual_delta(steps, state_vector)

        try:
            state_in = [float(v) for v in obs_frame.get('observation.state', [])]
            action_out = (
                [float(steps[0].get(k, 0.0)) for k in self.joint_features]
                if steps
                else []
            )
            names = self.joint_features + self.mobile_base_features
            state_dict = {
                names[i]: round(state_in[i], 4)
                for i in range(min(len(names), len(state_in)))
            }
            action_dict = {
                names[i]: round(action_out[i], 4)
                for i in range(min(len(names), len(action_out)))
            }
            self.log_debug('VLA DBG: state_in={}'.format(state_dict))
            self.log_debug('VLA DBG: action_out={}'.format(action_dict))
        except Exception:
            pass

        return steps, rtc_raw_model_chunk, inference_delay

    def _relative_rtc_steps(self):
        """(relative, normalizer, unnormalizer) steps of a joint-relative checkpoint, else None."""
        if not hasattr(self, '_rel_rtc_steps'):
            self._rel_rtc_steps = None
            try:
                from sobits_vla_common.lerobot_adapter import (
                    NormalizerProcessorStep, RelativeActionsProcessorStep,
                    UnnormalizerProcessorStep)
                pre = getattr(self.preprocessor, 'steps', None) or []
                post = getattr(self.postprocessor, 'steps', None) or []
                rel = next((s for s in pre if isinstance(s, RelativeActionsProcessorStep)
                            and s.enabled), None)
                if rel is not None:
                    self._rel_rtc_steps = (
                        rel,
                        next((s for s in pre if isinstance(s, NormalizerProcessorStep)), None),
                        next((s for s in post if isinstance(s, UnnormalizerProcessorStep)), None))
                    self.log_info(
                        'RTC: relative-action checkpoint, prefix re-anchored per inference.')
            except Exception as exc:
                self.log_warn(f'RTC relative-step lookup failed: {exc}')
        return self._rel_rtc_steps

    @staticmethod
    def _reanchor_rtc_prefix(prefix, state_old, rel_steps):
        """
        Model-space leftover anchored at state_old -> anchored at the state just cached.

        The leftover is normalized and relative to the state of the inference that produced it;
        a new chunk is relative to the current state, so RTC must compare like with like.
        """
        from sobits_vla_common.lerobot_adapter import (
            TransitionKey, create_transition, to_absolute_actions, to_relative_actions)
        rel, norm, unnorm = rel_steps
        state_new = rel.get_cached_state()
        a = prefix.detach().float().cpu()
        if unnorm is not None:
            a = unnorm(create_transition(action=a))[TransitionKey.ACTION].float().cpu()
        mask = rel._build_mask(a.shape[-1])
        s_old, s_new = (s.float().cpu().reshape(1, -1) if s.dim() == 1 else s.float().cpu()
                        for s in (state_old, state_new))
        a = to_relative_actions(to_absolute_actions(a, s_old, mask), s_new, mask)
        if norm is not None:
            a = norm(create_transition(action=a))[TransitionKey.ACTION]
        return a.to(dtype=prefix.dtype)

    def _apply_manual_delta(
        self, steps: List[Dict[str, float]], state_vector: Dict[str, float]
    ) -> None:
        """
        Add current state to model output in place.

        For policies that predict deltas but ship no
        AbsoluteActionsProcessorStep to do it themselves.

        Skips mobile-base and relative_exclude features (e.g. a gripper),
        which must stay absolute regardless of the policy's delta mode, and
        ee.* keys: SE(3) composition belongs only to the checkpoint's EE step.
        """
        has_absolute_step = False
        try:
            from sobits_vla_common.lerobot_adapter import AbsoluteActionsProcessorStep

            if self.postprocessor is not None:
                has_absolute_step = any(
                    isinstance(s, AbsoluteActionsProcessorStep)
                    for s in self.postprocessor.steps
                )
        except Exception:
            pass

        if has_absolute_step:
            return

        for step in steps:
            for key in list(step.keys()):
                if (
                    key in state_vector
                    and not key.startswith('ee.')
                    and key not in self.mobile_base_features
                    and key not in self.relative_exclude_features
                ):
                    step[key] = state_vector[key] + step[key]

    def _to_action_steps(self, raw_actions: Any) -> List[Dict[str, float]]:
        action_keys = self.joint_features + self.mobile_base_features + self.ee_features
        if not action_keys:
            return []

        if isinstance(raw_actions, dict):
            values = list(raw_actions.values())
            if values and isinstance(
                values[0], (list, tuple, np.ndarray) + _TENSOR_TYPES
            ):
                chunk_len = len(values[0])
                chunk: List[Dict[str, float]] = []
                for step_idx in range(chunk_len):
                    step = {}
                    for key in action_keys:
                        if key in raw_actions:
                            step[key] = float(raw_actions[key][step_idx])
                    if step:
                        chunk.append(step)
                return chunk
            return [
                {k: float(v) for k, v in raw_actions.items() if k in action_keys}
            ]

        if isinstance(raw_actions, _TENSOR_TYPES):
            raw_actions = raw_actions.detach().cpu().numpy()

        if isinstance(raw_actions, np.ndarray):
            if raw_actions.ndim == 3 and raw_actions.shape[0] == 1:
                raw_actions = raw_actions.squeeze(0)
            model_names = self.model_action_feature_names
            if model_names:
                action_keys_set = set(action_keys)

                def _resolve(name: str) -> Optional[str]:
                    if name in action_keys_set:
                        return name
                    aliased = self._BASE_KEY_ALIASES.get(name)
                    if aliased and aliased in action_keys_set:
                        return aliased
                    return None

                if raw_actions.ndim == 1:
                    step: Dict[str, float] = {}
                    for i in range(min(len(model_names), raw_actions.shape[0])):
                        resolved = _resolve(model_names[i])
                        if resolved is not None:
                            step[resolved] = float(raw_actions[i])
                    return [step]
                if raw_actions.ndim == 2:
                    result = []
                    for step_idx in range(raw_actions.shape[0]):
                        step = {}
                        for i in range(min(len(model_names), raw_actions.shape[1])):
                            resolved = _resolve(model_names[i])
                            if resolved is not None:
                                step[resolved] = float(raw_actions[step_idx, i])
                        result.append(step)
                    return result
            else:
                if raw_actions.ndim == 1:
                    return [
                        {
                            key: float(raw_actions[i])
                            for i, key in enumerate(action_keys)
                            if i < raw_actions.shape[0]
                        }
                    ]
                if raw_actions.ndim == 2:
                    return [
                        {
                            key: float(raw_actions[step_idx, i])
                            for i, key in enumerate(action_keys)
                            if i < raw_actions.shape[1]
                        }
                        for step_idx in range(raw_actions.shape[0])
                    ]

        return []
