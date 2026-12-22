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

# refactor-exempt: file over 600 lines, test module

import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from sobits_vla_deploy.action_interpolator import ActionInterpolator  # noqa: E402
from sobits_vla_deploy.deploy_node import ActionChunkBuffer, LeRobotDeployNode  # noqa: E402
from sobits_vla_deploy.episode_logger import EpisodeLogger  # noqa: E402
from sobits_vla_deploy.inference_engine import InferenceEngine  # noqa: E402


# --- ActionChunkBuffer tests ---

def _make_step(val: float) -> dict:
    return {'j0': val, 'j1': val * 2}


class TestActionChunkBufferBasic:

    def test_size_empty(self):
        buf = ActionChunkBuffer('weighted_average')
        assert buf.size() == 0

    def test_pop_empty_returns_none(self):
        buf = ActionChunkBuffer('weighted_average')
        assert buf.pop() is None

    def test_merge_and_pop(self):
        buf = ActionChunkBuffer('weighted_average')
        chunk = [_make_step(float(i)) for i in range(5)]
        buf.merge(chunk, overlap=0)
        assert buf.size() == 5
        first = buf.pop()
        assert first == {'j0': 0.0, 'j1': 0.0}
        assert buf.size() == 4

    def test_clear(self):
        buf = ActionChunkBuffer('weighted_average')
        buf.merge([_make_step(1.0), _make_step(2.0)], overlap=0)
        buf.clear()
        assert buf.size() == 0
        assert buf.pop() is None

    def test_merge_empty_chunk_is_noop(self):
        buf = ActionChunkBuffer('weighted_average')
        buf.merge([], overlap=0)
        assert buf.size() == 0


class TestActionChunkBufferAggregate:

    def test_weighted_average_overlap(self):
        buf = ActionChunkBuffer('weighted_average')
        buf.merge([{'j0': 0.0}], overlap=0)
        buf.merge([{'j0': 1.0}], overlap=1)
        step = buf.pop()
        assert step is not None
        assert abs(step['j0'] - 0.5) < 1e-9

    def test_newest_overlap(self):
        buf = ActionChunkBuffer('newest')
        buf.merge([{'j0': 0.0}], overlap=0)
        buf.merge([{'j0': 1.0}], overlap=1)
        step = buf.pop()
        assert step is not None
        assert abs(step['j0'] - 1.0) < 1e-9

    def test_overlap_larger_than_queue(self):
        buf = ActionChunkBuffer('weighted_average')
        buf.merge([_make_step(1.0)], overlap=0)
        buf.merge([_make_step(0.0), _make_step(2.0)], overlap=5)
        assert buf.size() == 2

    def test_left_over(self):
        import torch
        buf = ActionChunkBuffer('weighted_average')
        original_actions = torch.tensor([[0.0, 0.0], [1.0, 2.0], [2.0, 4.0], [3.0, 6.0]])
        processed_steps = [_make_step(float(i)) for i in range(4)]
        buf.replace(original_actions, processed_steps, delay=1)
        result = buf.left_over(2)
        assert result is not None
        assert result.shape == (3, 2)
        assert torch.allclose(result[0], torch.tensor([1.0, 2.0]))


# --- _to_action_steps tests (the live copy, InferenceEngine) ---

def _make_engine(
    joint_features=None, mobile_base_features=None, relative_exclude_features=None,
    postprocessor=None, ee_features=None, model_action_feature_names=None,
) -> InferenceEngine:
    """Minimal InferenceEngine with only what _to_action_steps reads set."""
    return InferenceEngine(
        policy=None,
        model_device='cpu',
        model_use_amp=False,
        control_hz=10.0,
        actions_per_chunk=50,
        chunk_size_threshold=0.6,
        async_enabled=True,
        single_step_mode=False,
        rtc_enabled=False,
        rtc_inference_delay=4,
        preprocessor=None,
        postprocessor=postprocessor,
        expected_state_dim=None,
        model_action_feature_names=model_action_feature_names,
        model_use_relative_actions=False,
        joint_features=joint_features if joint_features is not None else ['j0', 'j1', 'j2'],
        mobile_base_features=(
            mobile_base_features if mobile_base_features is not None else ['x.vel']
        ),
        relative_exclude_features=relative_exclude_features,
        ee_features=ee_features,
    )


class TestRtcDelayForecast:

    def test_slow_call_leaves_forecast_after_window(self, monkeypatch):
        import torch
        import sobits_vla_deploy.inference_engine as ie

        class _Stub(torch.nn.Module):
            def __init__(self):
                super().__init__()
                self.w = torch.nn.Parameter(torch.zeros(1))
                self.delays = []

            def predict_action_chunk(self, obs, inference_delay, prev_chunk_left_over):
                self.delays.append(inference_delay)
                return torch.zeros(1, 50, 4)

        engine = _make_engine()
        engine.policy, engine.rtc_enabled = _Stub(), True
        engine.latency_tracker = ie.deque(maxlen=ie.LATENCY_WINDOW)
        monkeypatch.setattr(ie, 'prepare_observation_for_inference', lambda o, d, task=None: o)
        # One 625 ms warm-up call, then steady 330 ms (fake clock: start, end per call).
        latencies = [0.625] + [0.33] * (ie.LATENCY_WINDOW + 1)
        ticks = iter([v for i, lat in enumerate(latencies) for v in (10.0 * i, 10.0 * i + lat)])
        monkeypatch.setattr(ie, 'monotonic', lambda: next(ticks))
        for _ in latencies:
            engine._predict_actions({'observation.state': torch.zeros(4)}, {}, rtc_prefix=None)
        assert engine.policy.delays[1] == 7      # ceil(0.625 / 0.1)
        assert engine.policy.delays[-1] == 4     # 625 ms aged out: ceil(0.33 / 0.1)


class TestRtcRelativeReanchor:

    def test_prefix_moves_to_new_anchor(self):
        import torch
        rp = pytest.importorskip('lerobot.processor')
        from sobits_vla_common.lerobot_adapter import TransitionKey

        def _scale(k):  # stand-in for a linear (un)normalizer
            return lambda t: {**t, TransitionKey.ACTION: t[TransitionKey.ACTION] * k}

        rel = rp.RelativeActionsProcessorStep(
            enabled=True, exclude_joints=['grip'], action_names=['a', 'b', 'grip'])
        rel._last_state = torch.tensor([[1.0, 2.0, 0.5]])
        old = torch.tensor([0.0, 0.0, 9.0])
        prefix = torch.tensor([[0.2, 0.4, 0.3], [0.6, 0.8, 0.3]])  # normalized = 2 x relative
        out = InferenceEngine._reanchor_rtc_prefix(prefix, old, (rel, _scale(2.0), _scale(0.5)))
        # Absolute targets are unchanged: (prefix / 2 + old) == (out / 2 + new) on a, b.
        torch.testing.assert_close(out[:, :2] / 2 + rel._last_state[0, :2], prefix[:, :2] / 2)
        torch.testing.assert_close(out[:, 2], prefix[:, 2])  # gripper stays absolute


class TestToActionSteps:

    def test_1d_numpy(self):
        engine = _make_engine()
        raw = np.array([1.0, 2.0, 3.0, 4.0], dtype=np.float32)
        steps = engine._to_action_steps(raw)
        assert len(steps) == 1
        assert steps[0] == {'j0': 1.0, 'j1': 2.0, 'j2': 3.0, 'x.vel': 4.0}

    def test_2d_numpy(self):
        engine = _make_engine()
        raw = np.array([[1.0, 2.0, 3.0, 4.0], [5.0, 6.0, 7.0, 8.0]], dtype=np.float32)
        steps = engine._to_action_steps(raw)
        assert len(steps) == 2
        assert steps[0]['j0'] == 1.0
        assert steps[1]['j0'] == 5.0

    def test_1d_truncated(self):
        engine = _make_engine()
        raw = np.array([1.0, 2.0], dtype=np.float32)
        steps = engine._to_action_steps(raw)
        assert len(steps) == 1
        assert 'j0' in steps[0]
        assert 'j1' in steps[0]
        assert 'j2' not in steps[0]

    def test_empty_action_keys(self):
        engine = _make_engine(joint_features=[], mobile_base_features=[])
        raw = np.array([1.0, 2.0], dtype=np.float32)
        steps = engine._to_action_steps(raw)
        assert steps == []

    def test_dict_input_flat(self):
        engine = _make_engine()
        raw = {'j0': 0.5, 'j1': 1.5, 'j2': 2.5, 'x.vel': 0.1, 'extra': 99.0}
        steps = engine._to_action_steps(raw)
        assert len(steps) == 1
        assert steps[0]['j0'] == 0.5
        assert 'extra' not in steps[0]

    def test_dict_input_chunked(self):
        engine = _make_engine()
        raw = {'j0': [0.0, 1.0], 'j1': [2.0, 3.0], 'j2': [4.0, 5.0], 'x.vel': [0.1, 0.2]}
        steps = engine._to_action_steps(raw)
        assert len(steps) == 2
        assert steps[0]['j0'] == 0.0
        assert steps[1]['j0'] == 1.0

    def test_unsupported_returns_empty(self):
        engine = _make_engine()
        steps = engine._to_action_steps('not_a_valid_type')
        assert steps == []


# --- _to_action_steps: ee.* action keys alongside hand joints ---


_EE_LEFT_KEYS = ['ee.left.x', 'ee.left.y', 'ee.left.z',
                 'ee.left.roll', 'ee.left.pitch', 'ee.left.yaw']
_HAND_JOINTS = ['hand_left_finger_l_mcp_joint', 'hand_left_finger_c_mcp_joint']


def _make_ee_engine(model_action_feature_names=None):
    return _make_engine(
        joint_features=_HAND_JOINTS,
        mobile_base_features=[],
        ee_features=_EE_LEFT_KEYS,
        model_action_feature_names=model_action_feature_names,
    )


class TestToActionStepsEE:

    def test_dict_input_includes_ee_keys(self):
        engine = _make_ee_engine()
        raw = {k: float(i) for i, k in enumerate(_HAND_JOINTS + _EE_LEFT_KEYS)}
        raw['extra'] = 99.0
        steps = engine._to_action_steps(raw)
        assert len(steps) == 1
        for k in _HAND_JOINTS + _EE_LEFT_KEYS:
            assert steps[0][k] == raw[k]
        assert 'extra' not in steps[0]

    def test_1d_numpy_with_model_names(self):
        names = _HAND_JOINTS + _EE_LEFT_KEYS
        engine = _make_ee_engine(model_action_feature_names=names)
        raw = np.array(list(range(len(names))), dtype=np.float32)
        steps = engine._to_action_steps(raw)
        assert len(steps) == 1
        for i, name in enumerate(names):
            assert steps[0][name] == float(i)

    def test_2d_numpy_chunk_with_model_names(self):
        names = _HAND_JOINTS + _EE_LEFT_KEYS
        engine = _make_ee_engine(model_action_feature_names=names)
        raw = np.stack([
            np.arange(len(names), dtype=np.float32),
            np.arange(len(names), dtype=np.float32) * 2,
        ])
        steps = engine._to_action_steps(raw)
        assert len(steps) == 2
        assert steps[0]['ee.left.x'] == float(len(_HAND_JOINTS))
        assert steps[1]['ee.left.x'] == float(len(_HAND_JOINTS)) * 2


# --- _apply_manual_delta tests ---


class TestApplyManualDelta:

    def test_adds_state_to_delta(self):
        engine = _make_engine(joint_features=['j0'], mobile_base_features=[])
        steps = [{'j0': 0.1}]
        engine._apply_manual_delta(steps, state_vector={'j0': 1.0})
        assert abs(steps[0]['j0'] - 1.1) < 1e-9

    def test_skips_mobile_base_features(self):
        engine = _make_engine(joint_features=['j0'], mobile_base_features=['x.vel'])
        steps = [{'j0': 0.1, 'x.vel': 0.5}]
        engine._apply_manual_delta(steps, state_vector={'j0': 1.0, 'x.vel': 2.0})
        assert abs(steps[0]['j0'] - 1.1) < 1e-9
        assert steps[0]['x.vel'] == 0.5

    def test_skips_relative_exclude_features(self):
        # e.g. hand_left fingers: never delta-converted regardless of the
        # policy's use_relative_actions mode.
        engine = _make_engine(
            joint_features=['j0', 'hand_left_finger_l_mcp_joint'],
            mobile_base_features=[],
            relative_exclude_features=['hand_left_finger_l_mcp_joint'],
        )
        steps = [{'j0': 0.1, 'hand_left_finger_l_mcp_joint': 0.3}]
        engine._apply_manual_delta(
            steps,
            state_vector={'j0': 1.0, 'hand_left_finger_l_mcp_joint': 1.5},
        )
        assert abs(steps[0]['j0'] - 1.1) < 1e-9
        assert steps[0]['hand_left_finger_l_mcp_joint'] == 0.3

    def test_ee_keys_never_delta_converted(self):
        # Per-component ee.* addition is wrong for rotations; only the
        # checkpoint's SE(3) EE step may compose EE actions.
        engine = _make_engine(joint_features=['j0'], mobile_base_features=[], ee_features=[
            'ee.left.x', 'ee.left.roll',
        ])
        steps = [{'j0': 0.1, 'ee.left.x': 0.02, 'ee.left.roll': -0.01}]
        engine._apply_manual_delta(
            steps, state_vector={'j0': 1.0, 'ee.left.x': 0.50, 'ee.left.roll': 0.10},
        )
        assert abs(steps[0]['j0'] - 1.1) < 1e-9
        assert steps[0]['ee.left.x'] == 0.02
        assert steps[0]['ee.left.roll'] == -0.01

    def test_noop_when_postprocessor_has_absolute_step(self):
        try:
            from sobits_vla_common.lerobot_adapter import AbsoluteActionsProcessorStep
        except ImportError:
            import pytest
            pytest.skip('sobits_vla_common.lerobot_adapter not importable in this env')

        class _FakePostprocessor:
            steps = [AbsoluteActionsProcessorStep.__new__(AbsoluteActionsProcessorStep)]

        engine = _make_engine(
            joint_features=['j0'], mobile_base_features=[],
            postprocessor=_FakePostprocessor(),
        )
        steps = [{'j0': 0.1}]
        engine._apply_manual_delta(steps, state_vector={'j0': 1.0})
        assert steps[0]['j0'] == 0.1


# --- ActionChunkBuffer: push/pop order + replace() ---


class TestActionChunkBufferOrder:

    def test_pop_returns_fifo_order(self):
        buf = ActionChunkBuffer('weighted_average')
        chunk = [_make_step(float(i)) for i in range(4)]
        buf.merge(chunk, overlap=0)
        popped = [buf.pop()['j0'] for _ in range(4)]
        assert popped == [0.0, 1.0, 2.0, 3.0]

    def test_replace_discards_delay_steps(self):
        import torch
        buf = ActionChunkBuffer('weighted_average')
        original = torch.tensor([[0.0], [1.0], [2.0], [3.0]])
        processed = [_make_step(float(i)) for i in range(4)]
        buf.replace(original, processed, delay=2)
        assert buf.size() == 2
        assert buf.pop()['j0'] == 2.0

    def test_replace_empty_inputs_is_noop(self):
        buf = ActionChunkBuffer('weighted_average')
        buf.merge([_make_step(1.0)], overlap=0)
        buf.replace(None, [], delay=0)
        assert buf.size() == 1

    def test_replace_executed_drops_steps_run_since_obs(self):
        import torch
        buf = ActionChunkBuffer('newest')
        old = torch.tensor([[float(i)] for i in range(10)])
        buf.replace(old, [_make_step(float(i)) for i in range(10)], delay=0)
        q_len_at_obs, prefix = buf.left_over_snapshot()
        assert q_len_at_obs == 10 and prefix[0, 0].item() == 0.0
        for _ in range(3):  # three control ticks while the model runs
            buf.pop()
        new = torch.tensor([[100.0 + i] for i in range(10)])
        executed = buf.replace_executed(new, [_make_step(100.0 + i) for i in range(10)],
                                        q_len_at_obs)
        # Forecast delay is irrelevant: the queue resumes at new[3], no skip.
        assert executed == 3
        assert buf.size() == 7 and buf.pop()['j0'] == 103.0
        assert buf.left_over(1)[0, 0].item() == 104.0

    def test_executed_counts_pops_since_the_chunk_took_over(self):
        buf = ActionChunkBuffer('newest')
        buf.merge_aligned([_make_step(float(i)) for i in range(10)], 0)
        for _ in range(3):
            buf.pop()
        assert buf.executed() == 3
        buf.merge_aligned([_make_step(100.0 + i) for i in range(10)], 7)
        assert buf.executed() == 0 and buf.pop()['j0'] == 100.0
        assert buf.executed() == 1
        buf.clear()
        assert buf.executed() == 0 and buf.pop() is None and buf.executed() == 0

    def test_replace_executed_from_empty_queue_keeps_whole_chunk(self):
        import torch
        buf = ActionChunkBuffer('newest')
        q_len_at_obs, prefix = buf.left_over_snapshot()
        assert q_len_at_obs == 0 and prefix is None
        new = torch.tensor([[float(i)] for i in range(5)])
        assert buf.replace_executed(new, [_make_step(float(i)) for i in range(5)], 0) == 0
        assert buf.size() == 5 and buf.pop()['j0'] == 0.0


# --- ActionInterpolator ---


class TestActionInterpolator:

    def test_multiplier_one_is_passthrough(self):
        interp = ActionInterpolator(1)
        assert not interp.enabled
        assert interp.needs_new_action()
        interp.add({'j0': 1.0})
        assert interp.get() == {'j0': 1.0}
        assert interp.needs_new_action()
        assert interp.get() is None

    def test_multiplier_greater_than_one_interpolates(self):
        interp = ActionInterpolator(4)
        assert interp.enabled
        interp.add({'j0': 0.0})  # first step: no prev, base-rate passthrough
        assert interp.get() == {'j0': 0.0}
        assert interp.needs_new_action()

        interp.add({'j0': 4.0})
        values = [interp.get()['j0'] for _ in range(4)]
        assert values == [1.0, 2.0, 3.0, 4.0]
        assert interp.needs_new_action()
        assert interp.get() is None

    def test_reset_clears_buffer_and_prev(self):
        interp = ActionInterpolator(3)
        interp.add({'j0': 0.0})
        interp.add({'j0': 3.0})
        interp.reset()
        assert interp.needs_new_action()
        interp.add({'j0': 9.0})
        # No prev after reset -> base-rate passthrough, not interpolated.
        assert interp.get() == {'j0': 9.0}

    def test_new_key_defaults_prev_to_its_own_value(self):
        interp = ActionInterpolator(2)
        interp.add({'j0': 0.0})
        interp.add({'j0': 0.0, 'j1': 10.0})
        first = interp.get()
        assert first['j1'] == 10.0  # prev.get('j1', v) == v -> no jump

    def test_invalid_multiplier_raises(self):
        with pytest.raises(ValueError):
            ActionInterpolator(0)


# --- EpisodeLogger.evaluate_termination ---

def _make_logger(tmp_path, **kwargs):
    """sim_enabled=False skips the gz poller thread and blocking begin_episode reads."""
    defaults = {
        'log_dir': str(tmp_path),
        'world_name': 'test_world',
        'robot_name': 'robot',
        'block_name': 'block',
        'spawn_z': 0.0,
        'block_z': 0.5,
        'tilt_threshold_deg': 30.0,
        'episode_timeout_s': 60.0,
        'lift_success_m': 0.05,
        'fall_z_drop_m': 0.15,
        'success_settle_s': 2.0,
        'sim_enabled': False,
    }
    defaults.update(kwargs)
    logger = EpisodeLogger(**defaults)
    logger.begin_episode()
    return logger


def _set_poses(logger, block=None, robot=None):
    with logger._pose_lock:
        if block is not None:
            logger._cached_block_pose = block
        if robot is not None:
            logger._cached_robot_pose = robot


def _pose(x=0.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0):
    return {'x': x, 'y': y, 'z': z, 'roll': roll, 'pitch': pitch, 'yaw': yaw}


class TestEvaluateTerminationPick:

    def test_lift_success_after_settle(self, tmp_path):
        logger = _make_logger(tmp_path)
        _set_poses(logger, block=_pose(z=0.5 + 0.10))
        outcome = logger.evaluate_termination(elapsed_sim_s=3.0)
        assert outcome == 'success_lift'

    def test_lift_ignored_during_settle(self, tmp_path):
        logger = _make_logger(tmp_path)
        _set_poses(logger, block=_pose(z=0.5 + 0.10))
        outcome = logger.evaluate_termination(elapsed_sim_s=0.5)
        assert outcome is None
        # Still tracked for the end-of-episode summary.
        assert logger._max_block_lift > 0.05

    def test_lift_hold_rejects_a_bounce_and_accepts_a_held_lift(self, tmp_path):
        logger = _make_logger(tmp_path, lift_hold_s=1.0)
        _set_poses(logger, block=_pose(z=0.5 + 0.07))  # bounce: above for 0.3 s only
        assert logger.evaluate_termination(elapsed_sim_s=3.0) is None
        assert logger.evaluate_termination(elapsed_sim_s=3.3) is None
        _set_poses(logger, block=_pose(z=0.5))
        assert logger.evaluate_termination(elapsed_sim_s=3.5) is None
        _set_poses(logger, block=_pose(z=0.5 + 0.07))  # held: the clock restarts here
        assert logger.evaluate_termination(elapsed_sim_s=4.0) is None
        assert logger.evaluate_termination(elapsed_sim_s=4.9) is None
        assert logger.evaluate_termination(elapsed_sim_s=5.0) == 'success_lift'
        assert logger._max_block_lift > 0.05

    def test_lift_needs_the_object_near_the_ee_when_a_grasp_radius_is_set(self, tmp_path):
        logger = _make_logger(tmp_path, grasp_radius_m=0.08)
        _set_poses(logger, block=_pose(z=0.5 + 0.10))
        logger._log.last_ee_block_dist = 0.15  # lifted, but riding on the hand
        assert logger.evaluate_termination(elapsed_sim_s=3.0) is None
        logger._log.last_ee_block_dist = 0.03  # in the pinch
        assert logger.evaluate_termination(elapsed_sim_s=3.5) == 'success_lift'

    def test_lift_below_threshold_no_success(self, tmp_path):
        logger = _make_logger(tmp_path)
        _set_poses(logger, block=_pose(z=0.5 + 0.01))
        outcome = logger.evaluate_termination(elapsed_sim_s=3.0)
        assert outcome is None

    def test_timeout(self, tmp_path):
        logger = _make_logger(tmp_path)
        _set_poses(logger, block=_pose(z=0.5), robot=_pose(z=0.0))
        outcome = logger.evaluate_termination(elapsed_sim_s=60.0)
        assert outcome == 'timeout'

    def test_fallen_by_tilt(self, tmp_path):
        logger = _make_logger(tmp_path)
        _set_poses(logger, robot=_pose(z=0.0, roll=0.7))  # > 30 deg (0.524 rad)
        assert logger.evaluate_termination(elapsed_sim_s=1.0) is None  # one reading: unconfirmed
        _set_poses(logger, robot=_pose(z=0.0, roll=0.75))
        assert logger.evaluate_termination(elapsed_sim_s=1.2) == 'fallen'
        assert logger._log.max_robot_tilt == pytest.approx(0.75)

    def test_fallen_by_z_drop(self, tmp_path):
        logger = _make_logger(tmp_path)
        _set_poses(logger, robot=_pose(z=-0.20))  # drop 0.20 > fall_z_drop_m 0.15
        assert logger.evaluate_termination(elapsed_sim_s=1.0) is None
        _set_poses(logger, robot=_pose(z=-0.25))
        assert logger.evaluate_termination(elapsed_sim_s=1.2) == 'fallen'

    def test_fall_counts_readings_not_ticks(self, tmp_path):
        logger = _make_logger(tmp_path)
        _set_poses(logger, robot=_pose(roll=0.7))
        for k in range(5):  # the control loop re-reads the same cached pose every tick
            assert logger.evaluate_termination(elapsed_sim_s=1.0 + 0.05 * k) is None

    def test_single_tilt_spike_is_rejected_and_counted(self, tmp_path):
        logger = _make_logger(tmp_path)
        _set_poses(logger, robot=_pose(roll=2.666))  # 152.8 deg on a standing robot (T0b ep 26)
        assert logger.evaluate_termination(elapsed_sim_s=0.3) is None
        _set_poses(logger, robot=_pose())
        assert logger.evaluate_termination(elapsed_sim_s=0.5) is None
        assert logger._log.fall_readings_rejected == 1
        assert logger._log.max_robot_tilt < 0.1  # the spike does not reach the summary
        assert logger._log._build_summary('timeout', 1.0)['fall_readings_rejected'] == 1

    def test_fall_confirm_one_restores_single_reading_rule(self, tmp_path):
        logger = _make_logger(tmp_path, fall_confirm_readings=1)
        _set_poses(logger, robot=_pose(roll=0.7))
        assert logger.evaluate_termination(elapsed_sim_s=1.0) == 'fallen'

    def test_poll_started_before_seed_is_dropped(self, tmp_path):
        import threading
        from sobits_vla_deploy.episode_logging.scene_probe import ScenePoller
        started, release = threading.Event(), threading.Event()
        stale = _pose(x=-3.399, y=1.181)  # previous episode's end pose

        calls, hold = [], threading.Event()

        def slow_pose(name):  # first read began before the reset teleport; later ones never return
            calls.append(name)
            if len(calls) <= 2:
                started.set()
                release.wait(2.0)
                return stale
            hold.wait(2.0)
            return None
        scene = ScenePoller('w', 'robot', 'block', True, pose_fn=slow_pose)
        scene.start()
        try:
            assert started.wait(2.0)
            fresh = _pose(x=-3.5, y=1.5)
            scene.seed(fresh, _pose(z=1.06))  # begin_episode's fresh read
            release.set()
            import time
            time.sleep(0.1)
            assert scene.read_cached()[0] == fresh
        finally:
            release.set()
            hold.set()
            scene.shutdown()

    def test_no_cached_poses_no_crash(self, tmp_path):
        logger = _make_logger(tmp_path)
        outcome = logger.evaluate_termination(elapsed_sim_s=1.0)
        assert outcome is None

    def test_inactive_logger_returns_none(self, tmp_path):
        logger = _make_logger(tmp_path)
        logger.end_episode('manual_stop')
        _set_poses(logger, block=_pose(z=10.0))
        assert logger.evaluate_termination(elapsed_sim_s=3.0) is None


class TestEvaluateTerminationPlace:

    def _place_logger(self, tmp_path, monkeypatch, goal_xy=(1.0, 1.0), **kwargs):
        kwargs.setdefault('place_z_max_m', 0.0)
        logger = _make_logger(
            tmp_path,
            goal_name='goal_bin',
            place_radius_m=0.12,
            place_settle_s=1.0,
            **kwargs,
        )
        logger._pose_fn = lambda name: {
            'x': goal_xy[0], 'y': goal_xy[1], 'z': 0.0,
            'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0,
        }
        # sim_enabled=False starts no goal thread: fill the goal cache by hand.
        logger._scene.refresh_goal()
        return logger

    def test_goal_radius_and_z_condition_then_settle(self, tmp_path, monkeypatch):
        logger = self._place_logger(tmp_path, monkeypatch)
        # First tick: lift crosses threshold and settled -> sets _lifted,
        # but block isn't at the goal yet, so no success returned.
        _set_poses(logger, block=_pose(x=5.0, y=5.0, z=0.5 + 0.10))
        assert logger.evaluate_termination(elapsed_sim_s=3.0) is None
        assert logger._lifted is True

        # Now at the goal, radius+z satisfied, but settle timer hasn't elapsed.
        _set_poses(logger, block=_pose(x=1.0, y=1.0, z=0.0))
        assert logger.evaluate_termination(elapsed_sim_s=3.5) is None

        # Settle timer elapsed (>= place_settle_s after goal_reached_at).
        outcome = logger.evaluate_termination(elapsed_sim_s=4.5)
        assert outcome == 'success_place'

    def test_goal_pose_is_reread_when_the_bowl_moves(self, tmp_path, monkeypatch):
        goal = {'xy': (1.0, 1.0)}
        logger = self._place_logger(tmp_path, monkeypatch)
        logger._pose_fn = lambda name: {
            'x': goal['xy'][0], 'y': goal['xy'][1], 'z': 0.0,
            'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0,
        }
        logger._scene.refresh_goal()
        _set_poses(logger, block=_pose(x=5.0, y=5.0, z=0.5 + 0.10))
        assert logger.evaluate_termination(elapsed_sim_s=3.0) is None
        # Bowl shoved to (2, 2); block lands there. Cached (1, 1) would never match.
        goal['xy'] = (2.0, 2.0)
        logger._scene.refresh_goal()  # the goal thread's periodic re-read
        _set_poses(logger, block=_pose(x=2.0, y=2.0, z=0.0))
        assert logger.evaluate_termination(elapsed_sim_s=4.5) is None
        assert logger.evaluate_termination(elapsed_sim_s=5.6) == 'success_place'

    def test_goal_lookup_never_runs_in_evaluate(self, tmp_path, monkeypatch):
        logger = self._place_logger(tmp_path, monkeypatch)

        def _fail(*_a, **_k):
            raise AssertionError('pose read on the control tick')
        logger._pose_fn = _fail
        _set_poses(logger, block=_pose(x=5.0, y=5.0, z=0.5 + 0.10))
        for t in (3.0, 4.5, 6.0, 7.5):
            assert logger.evaluate_termination(elapsed_sim_s=t) is None

    def test_summary_success_flag_covers_place(self, tmp_path, monkeypatch):
        import json
        logger = self._place_logger(tmp_path, monkeypatch)
        logger.end_episode('success_place')
        text = next(tmp_path.glob('episode_*.jsonl')).read_text()
        lines = [json.loads(ln) for ln in text.splitlines()]
        summary = [d for d in lines if d.get('type') == 'summary'][0]
        assert summary['outcome'] == 'success_place' and summary['success'] is True

    def test_leaving_goal_resets_settle_timer(self, tmp_path, monkeypatch):
        logger = self._place_logger(tmp_path, monkeypatch)
        _set_poses(logger, block=_pose(x=5.0, y=5.0, z=0.5 + 0.10))
        logger.evaluate_termination(elapsed_sim_s=3.0)

        _set_poses(logger, block=_pose(x=1.0, y=1.0, z=0.0))
        logger.evaluate_termination(elapsed_sim_s=3.5)  # goal_reached_at = 3.5

        _set_poses(logger, block=_pose(x=5.0, y=5.0, z=0.0))  # leaves goal
        logger.evaluate_termination(elapsed_sim_s=4.0)

        _set_poses(logger, block=_pose(x=1.0, y=1.0, z=0.0))  # back at goal
        assert logger.evaluate_termination(elapsed_sim_s=4.6) is None  # only 0.6s since re-entry

    def test_z_max_condition_blocks_success(self, tmp_path, monkeypatch):
        logger = self._place_logger(tmp_path, monkeypatch, place_z_max_m=0.05)
        _set_poses(logger, block=_pose(x=5.0, y=5.0, z=0.5 + 0.10))
        logger.evaluate_termination(elapsed_sim_s=3.0)

        _set_poses(logger, block=_pose(x=1.0, y=1.0, z=0.20))  # in radius, too high
        outcome = logger.evaluate_termination(elapsed_sim_s=5.0)
        assert outcome is None

    def test_drop_abort_fires_after_dwell(self, tmp_path, monkeypatch):
        logger = self._place_logger(
            tmp_path, monkeypatch, drop_abort_s=1.0, drop_abort_z_max_m=0.05,
        )
        _set_poses(logger, block=_pose(x=5.0, y=5.0, z=0.5 + 0.10))
        logger.evaluate_termination(elapsed_sim_s=3.0)  # sets _lifted

        # Object at rest, low, far from goal -> dwell clock starts.
        _set_poses(logger, block=_pose(x=9.0, y=9.0, z=0.0))
        assert logger.evaluate_termination(elapsed_sim_s=3.5) is None
        assert logger.evaluate_termination(elapsed_sim_s=4.0) is None
        outcome = logger.evaluate_termination(elapsed_sim_s=4.6)  # >= 1.0s dwell
        assert outcome == 'dropped'

    def test_drop_abort_disabled_by_default(self, tmp_path, monkeypatch):
        logger = self._place_logger(tmp_path, monkeypatch)  # drop_abort_s=0.0
        _set_poses(logger, block=_pose(x=5.0, y=5.0, z=0.5 + 0.10))
        logger.evaluate_termination(elapsed_sim_s=3.0)

        _set_poses(logger, block=_pose(x=9.0, y=9.0, z=0.0))
        outcome = logger.evaluate_termination(elapsed_sim_s=50.0)  # under the 60s timeout
        assert outcome is None


class TestCheckNoDeprecatedExcludeEEPoses:
    """Pure staticmethod -- no Node instance needed."""

    def test_old_key_set_raises(self):
        with pytest.raises(ValueError, match='robot.exclude.ee_poses was renamed'):
            LeRobotDeployNode._check_no_deprecated_exclude_ee_poses(['right'])

    def test_old_key_empty_is_allowed(self):
        LeRobotDeployNode._check_no_deprecated_exclude_ee_poses([])


# --- _refresh_and_engage_servo: unit-tested against a stub node ---


class _StubLogger:
    def __init__(self):
        self.warnings = []

    def warning(self, msg):
        self.warnings.append(msg)


class _StubObsBuilder:
    def __init__(self, refresh_ok, state_vector=None):
        self._refresh_ok = refresh_ok
        self.state_vector = state_vector or {}
        self.refresh_calls = 0

    def refresh_ee_state(self, tf_buffer):
        self.refresh_calls += 1
        return self._refresh_ok


class _StubServoTargets:
    def __init__(self):
        self.engage_calls = []
        self.engage_stamps = []
        self.disable_calls = 0

    def engage(self, state_vector, now_msg=None):
        self.engage_calls.append(state_vector)
        self.engage_stamps.append(now_msg)
        return bool(state_vector)

    def disable_tracking(self):
        self.disable_calls += 1


class _StubNode:
    """Bare stand-in exposing only what _refresh_and_engage_servo reads."""

    def __init__(self, obs_builder, servo_targets):
        self._obs_builder = obs_builder
        self._tf_buffer = object()
        self._servo_targets = servo_targets
        self._odom_targets = None
        self._logger = _StubLogger()

    def _measured_targets(self):
        return LeRobotDeployNode._measured_targets(self)

    def get_logger(self):
        return self._logger

    def get_clock(self):
        return _StubClock()


class _StubClock:
    """Clock whose now().to_msg() is a fixed marker."""

    def now(self):
        return self

    def to_msg(self):
        return 'now'


class TestRefreshAndEngageServo:

    def test_refresh_failure_disables_and_never_engages(self):
        obs_builder = _StubObsBuilder(refresh_ok=False, state_vector={'ee.left.x': 1.0})
        servo_targets = _StubServoTargets()
        node = _StubNode(obs_builder, servo_targets)

        LeRobotDeployNode._refresh_and_engage_servo(node)

        assert obs_builder.refresh_calls == 1
        assert servo_targets.disable_calls == 1
        assert servo_targets.engage_calls == []  # never seeded from stale state
        assert node._logger.warnings  # warns about the failed refresh

    def test_refresh_success_engages_with_state_vector(self):
        state = {'ee.left.x': 0.5}
        obs_builder = _StubObsBuilder(refresh_ok=True, state_vector=state)
        servo_targets = _StubServoTargets()
        node = _StubNode(obs_builder, servo_targets)

        LeRobotDeployNode._refresh_and_engage_servo(node)

        assert servo_targets.engage_calls == [state]
        assert servo_targets.engage_stamps == ['now']  # the seed is broadcast as the target
        assert servo_targets.disable_calls == 0


class TestPublishServoStep:
    """Each servo step bounds its lead by the pose measured at that tick, not at inference."""

    def test_refreshes_ee_state_before_publishing(self):
        class _MovingObs(_StubObsBuilder):
            def refresh_ee_state(self, tf_buffer):
                super().refresh_ee_state(tf_buffer)
                self.state_vector['ee.right.y'] += 0.1   # the arm moved since the snapshot
                return True

        class _Recorder:
            def __init__(self):
                self.calls = []

            def publish_step(self, step, now, measured=None):
                self.calls.append((step, now, dict(measured)))

        obs_builder = _MovingObs(refresh_ok=True, state_vector={'ee.right.y': 0.0})
        servo_targets = _Recorder()
        node = _StubNode(obs_builder, servo_targets)

        LeRobotDeployNode._publish_servo_step(node, {'ee.right.y': 0.3}, 'now')

        assert obs_builder.refresh_calls == 1
        assert servo_targets.calls == [({'ee.right.y': 0.3}, 'now', {'ee.right.y': 0.1})]


class TestLoggedEeSpec:
    """logging.ee_name picks the arm the step log (and grasp_radius_m) follows."""

    @staticmethod
    def _node(name):
        from types import SimpleNamespace
        warnings = []
        specs = [SimpleNamespace(name='left', source_frame='hand_left_end_effector_link'),
                 SimpleNamespace(name='right', source_frame='hand_right_end_effector_link')]
        logger = SimpleNamespace(warn=lambda msg, **kw: warnings.append(msg))
        node = SimpleNamespace(_ee_poses=specs, _log_ee_name=name, get_logger=lambda: logger)
        return node, warnings

    def test_default_is_first_arm(self):
        node, warnings = self._node('')
        assert LeRobotDeployNode._logged_ee_spec(node).name == 'left' and not warnings

    def test_named_arm(self):
        node, _ = self._node('right')
        spec = LeRobotDeployNode._logged_ee_spec(node)
        assert spec.source_frame == 'hand_right_end_effector_link'

    def test_unknown_name_warns_and_falls_back(self):
        node, warnings = self._node('middle')
        assert LeRobotDeployNode._logged_ee_spec(node).name == 'left' and warnings

    def test_no_ee_poses(self):
        node, _ = self._node('right')
        node._ee_poses = []
        assert LeRobotDeployNode._logged_ee_spec(node) is None


class TestServoParamsFile:
    """ee_servo.servo_params_file of a deploy config -> the extra servo yaml for the launch."""

    def _cfg(self, tmp_path, extra):
        cfg = tmp_path / 'deploy.yaml'
        cfg.write_text('/**:\n  ros__parameters:\n    ee_servo:\n      max_lag_m: 0.1\n' + extra)
        return str(cfg)

    def test_unset_is_empty(self, tmp_path):
        from sobits_vla_deploy.launch_helpers import servo_params_file
        assert servo_params_file(self._cfg(tmp_path, '')) == ''
        assert servo_params_file('') == ''

    def test_bare_name_resolves_next_to_the_config(self, tmp_path):
        from sobits_vla_deploy.launch_helpers import servo_params_file
        (tmp_path / 'servo.yaml').write_text('/**: {}\n')
        cfg = self._cfg(tmp_path, '      servo_params_file: servo.yaml\n')
        assert servo_params_file(cfg) == str(tmp_path / 'servo.yaml')

    def test_missing_file_raises(self, tmp_path):
        from sobits_vla_deploy.launch_helpers import servo_params_file
        with pytest.raises(FileNotFoundError):
            servo_params_file(self._cfg(tmp_path, '      servo_params_file: nope.yaml\n'))


class TestRandomResetHeightAndFixedRobot:
    """
    Random reset heights take the settled read; a rig without a sim entity a fixed pose.

    on_surface tasks (a random shelf level) use the settled block read as the lift baseline; a
    floating rig stands at task.common.robot_world_pose.
    """

    def _sim_logger(self, tmp_path, block_z_live):
        reads = iter([_pose(z=1.20), _pose(z=1.062), _pose(z=1.060)])  # mid-teleport, then settled
        poses = {'block': None}

        def pose_fn(name):
            if name != 'block':
                return None
            poses['block'] = next(reads, poses['block'])
            return dict(poses['block'])

        logger = EpisodeLogger(log_dir=str(tmp_path), robot_name='', block_name='block',
                               block_z=0.097, block_z_live=block_z_live, sim_enabled=True,
                               pose_fn=pose_fn)
        logger._scene.shutdown()  # no poller thread: the reads above are begin_episode's
        return logger

    def test_live_baseline_is_the_settled_read(self, tmp_path, monkeypatch):
        import sobits_vla_deploy.episode_logger as el
        monkeypatch.setattr(el.time, 'sleep', lambda s: None)
        logger = self._sim_logger(tmp_path, True)
        logger.begin_episode()
        assert logger._baseline_block_z == pytest.approx(1.060)

    def test_without_live_a_far_read_falls_back_to_the_configured_height(self, tmp_path):
        logger = self._sim_logger(tmp_path, False)
        logger.begin_episode()
        assert logger._baseline_block_z == pytest.approx(0.097)

    def test_fixed_robot_pose_without_a_sim_entity(self, tmp_path):
        spot = _pose(x=-3.5, y=1.178, yaw=-1.57)
        # a pose source that answers any name (zeros for ''): the fixed pose still wins
        logger = _make_logger(tmp_path, robot_name='', robot_world_pose=spot, sim_enabled=True,
                              pose_fn=lambda name: _pose())
        logger._scene.shutdown()
        robot, block = logger._scene.fresh_block_and_robot()
        assert robot == spot and block == _pose()
