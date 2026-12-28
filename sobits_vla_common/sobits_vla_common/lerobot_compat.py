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
Monkey patches applied on top of lerobot 0.6.0.

sobits_vla_tools targets lerobot >= 0.6.0 only (0.5.1 support was dropped —
see docs/lerobot_v060_migration_plan.md). Each patch below documents why it
is still needed against the 0.6.0 source; patches that upstream fixed are
removed rather than kept as version-gated no-ops.
"""
# refactor-exempt: file over 600 lines, one patch set per lerobot pin

from __future__ import annotations

import logging

# Single source of truth for lerobot version gating — see lerobot_adapter.py.
from sobits_vla_common.lerobot_adapter import IS_V06, LEROBOT_VERSION  # noqa: F401


logger = logging.getLogger(__name__)

# Idempotency flags
_bool_quantile_normalization_patched = False
_pi05_action_dim_padding_patched = False
_processor_registry_patched = False
_pi0fast_peft_targets_patched = False
_pi05_from_pretrained_patched = False
_vla_jepa_image_resize_patched = False
_ee_relative_registered = False
_pin_padded_action_dims_patched = False
_pose_record_features_patched = False
# Dataset records kept for other tools (yubi-sw / rebake pose records), never policy features.
POSE_RECORD_PREFIXES = ('observation.pose.', 'action.pose.')
# E0: pin padded action dims at inference (env SOBITS_PIN_PAD_DIMS=1); settable at runtime for A/B.
PIN_PAD_DIMS = False

_EE_WRAPPED = '_sobits_ee_relative_wrapped'


def _resize_image_features(batch: dict, image_keys, target: tuple) -> dict:
    """
    Return a copy of ``batch`` with every image feature resized to ``target``.

    Handles both [B, C, H, W] frames and [B, T, C, H, W] video windows.
    Area interpolation matches what VLAJEPAPolicy.predict_action uses for
    its own ``resize_images_to`` handling.
    """
    import torch.nn.functional as F

    h, w = target
    out = dict(batch)
    for key in image_keys:
        t = out.get(key)
        if t is None or t.shape[-2:] == (h, w):
            continue
        if t.ndim == 5:
            b, n = t.shape[:2]
            t = F.interpolate(t.flatten(0, 1), size=(h, w), mode='area')
            t = t.reshape(b, n, *t.shape[1:])
        else:
            t = F.interpolate(t, size=(h, w), mode='area')
        out[key] = t
    return out


def _patch_bool_quantile_normalization() -> None:
    """
    Cast torch.bool tensors/stats to float before quantile normalization.

    `_NormalizationMixin._apply_transform` in lerobot 0.6.0 is byte-identical
    to 0.5.1 in this regard — still no `torch.bool` handling — so this patch
    remains necessary. Upstreaming candidate.
    """
    global _bool_quantile_normalization_patched
    if _bool_quantile_normalization_patched:
        return
    try:
        import torch
        from lerobot.processor.normalize_processor import _NormalizationMixin

        orig = _NormalizationMixin._apply_transform

        def _patched(self, tensor, key, feature_type, *, inverse=False):
            if tensor.dtype == torch.bool:
                tensor = tensor.float()
                # Also cast cached stats so q99 - q01 doesn't fail
                if key in self._tensor_stats:
                    stats = self._tensor_stats[key]
                    for stat_key in ('q01', 'q99', 'q10', 'q90', 'min', 'max', 'mean', 'std'):
                        if stat_key in stats and stats[stat_key].dtype == torch.bool:
                            stats[stat_key] = stats[stat_key].float()
            return orig(self, tensor, key, feature_type, inverse=inverse)

        _NormalizationMixin._apply_transform = _patched
        logger.info(
            'Patched _NormalizationMixin._apply_transform '
            'for boolean quantile normalization.'
        )
    except Exception as e:
        logger.debug(f'Could not patch _NormalizationMixin: {e}')
    finally:
        _bool_quantile_normalization_patched = True


# refactor-exempt: verbatim lerobot upstream body with the fix applied
def _patch_pi05_action_dim_padding() -> None:
    """
    Zero-pad/truncate pi0/pi05/pi0fast action & state projections on load.

    `_fix_pytorch_state_dict_keys` is byte-identical for pi0/pi05/pi0_fast in
    lerobot 0.6.0 — still no upstream action/state-dim padding or truncation
    — so this patch remains necessary. Upstreaming candidate.
    """
    global _pi05_action_dim_padding_patched
    if _pi05_action_dim_padding_patched:
        return
    try:
        import torch

        def make_patched_fix(orig_fix):
            def _patched_fix(self, state_dict, model_config):
                fixed = orig_fix(self, state_dict, model_config)

                model_action_dim = self.model.action_in_proj.in_features

                # PI0 has state_proj, PI05 does not.
                model_state_dim = None
                if hasattr(self.model, 'state_proj'):
                    model_state_dim = self.model.state_proj.in_features

                for key in list(fixed.keys()):
                    val = fixed[key]

                    # action_in_proj.weight: (width, ckpt_dim) → (width, model_dim)
                    if key.endswith('action_in_proj.weight') and val.ndim == 2:
                        if val.shape[1] < model_action_dim:
                            extra = model_action_dim - val.shape[1]
                            pad = torch.zeros(
                                val.shape[0], extra,
                                dtype=val.dtype, device=val.device
                            )
                            fixed[key] = torch.cat([val, pad], dim=1)
                        elif val.shape[1] > model_action_dim:
                            fixed[key] = val[:, :model_action_dim]

                    # action_out_proj.weight: (ckpt_dim, width) → (model_dim, width)
                    elif key.endswith('action_out_proj.weight') and val.ndim == 2:
                        if val.shape[0] < model_action_dim:
                            extra = model_action_dim - val.shape[0]
                            pad = torch.zeros(
                                extra, val.shape[1],
                                dtype=val.dtype, device=val.device
                            )
                            fixed[key] = torch.cat([val, pad], dim=0)
                        elif val.shape[0] > model_action_dim:
                            fixed[key] = val[:model_action_dim, :]

                    # action_out_proj.bias: (ckpt_dim,) → (model_dim,)
                    elif key.endswith('action_out_proj.bias') and val.ndim == 1:
                        if val.shape[0] < model_action_dim:
                            extra = model_action_dim - val.shape[0]
                            pad = torch.zeros(extra, dtype=val.dtype, device=val.device)
                            fixed[key] = torch.cat([val, pad], dim=0)
                        elif val.shape[0] > model_action_dim:
                            fixed[key] = val[:model_action_dim]

                    # state_proj.weight: (width, ckpt_dim) → (width, model_dim)
                    elif (
                        key.endswith('state_proj.weight') and val.ndim == 2
                        and model_state_dim is not None
                    ):
                        if val.shape[1] < model_state_dim:
                            extra = model_state_dim - val.shape[1]
                            pad = torch.zeros(
                                val.shape[0], extra,
                                dtype=val.dtype, device=val.device
                            )
                            fixed[key] = torch.cat([val, pad], dim=1)
                        elif val.shape[1] > model_state_dim:
                            fixed[key] = val[:, :model_state_dim]

                return fixed
            return _patched_fix

        try:
            from lerobot.policies.pi05.modeling_pi05 import PI05Policy
            orig_fix_pi05 = PI05Policy._fix_pytorch_state_dict_keys
            PI05Policy._fix_pytorch_state_dict_keys = make_patched_fix(orig_fix_pi05)
            logger.info(
                'Patched PI05Policy._fix_pytorch_state_dict_keys '
                'for action/state dim padding.'
            )
        except ImportError:
            pass

        try:
            from lerobot.policies.pi0.modeling_pi0 import PI0Policy
            orig_fix_pi = PI0Policy._fix_pytorch_state_dict_keys
            PI0Policy._fix_pytorch_state_dict_keys = make_patched_fix(orig_fix_pi)
            logger.info(
                'Patched PI0Policy._fix_pytorch_state_dict_keys '
                'for action/state dim padding.'
            )
        except ImportError:
            pass

        try:
            from lerobot.policies.pi0_fast.modeling_pi0_fast import PI0FastPolicy
            orig_fix_pi_fast = PI0FastPolicy._fix_pytorch_state_dict_keys
            PI0FastPolicy._fix_pytorch_state_dict_keys = make_patched_fix(orig_fix_pi_fast)
            logger.info(
                'Patched PI0FastPolicy._fix_pytorch_state_dict_keys '
                'for action/state dim padding.'
            )
        except ImportError:
            pass
    except Exception as e:
        logger.debug(f'Could not patch policies for action dim padding: {e}')
    finally:
        _pi05_action_dim_padding_patched = True


def _patch_processor_registry() -> None:
    """
    Register 'delta_actions_processor' as a loader alias for the native key.

    The native key is 'relative_actions_processor'. lerobot 0.6.0 natively
    registers the relative-action step under
    'relative_actions_processor' (RelativeActionsProcessorStep). Processor
    pipelines serialized under lerobot 0.5.1 used the old key
    'delta_actions_processor' — without this alias, loading such a pipeline
    in 0.6.0 fails registry lookup. This mirrors (in reverse direction) the
    alias we used to need on 0.5.1.
    """
    global _processor_registry_patched
    if _processor_registry_patched:
        return
    try:
        from sobits_vla_common.lerobot_adapter import ProcessorStepRegistry

        # Public register()/get() API: get() KeyErrors if nothing to alias from,
        # register() ValueErrors if the alias already exists — skip quietly either way.
        try:
            step_cls = ProcessorStepRegistry.get('relative_actions_processor')
            # register() also overwrites step_cls._registry_name (used when SERIALIZING) —
            # restore the native name so we keep writing stock-0.6.0-loadable pipelines.
            native_name = getattr(step_cls, '_registry_name', 'relative_actions_processor')
            ProcessorStepRegistry.register('delta_actions_processor')(step_cls)
            step_cls._registry_name = native_name
            logger.info(
                "Registered alias 'delta_actions_processor' "
                "-> 'relative_actions_processor' via ProcessorStepRegistry.register()."
            )
        except KeyError:
            logger.debug("'relative_actions_processor' not registered — nothing to alias.")
        except ValueError:
            logger.debug(
                "'delta_actions_processor' already registered — alias not needed."
            )
    except Exception as e:
        logger.warning(f'Could not register delta_actions_processor alias: {e}')
    finally:
        _processor_registry_patched = True


def _patch_pi0fast_peft_targets() -> None:
    """
    Supply default LoRA target modules for PI0FastPolicy.

    `PI0FastPolicy` in lerobot 0.6.0 still has no `_get_default_peft_targets`
    override (the base `PreTrainedPolicy` implementation returns `None`), so
    pi0fast LoRA still needs this patch. Upstreaming candidate. The
    qualname check below makes this idempotent-safe even if upstream adds
    the override in a future release: the patch becomes a no-op instead of
    shadowing a real implementation.
    """
    global _pi0fast_peft_targets_patched
    if _pi0fast_peft_targets_patched:
        return
    try:
        from lerobot.policies.pi0_fast.modeling_pi0_fast import PI0FastPolicy
        qualname = getattr(PI0FastPolicy._get_default_peft_targets, '__qualname__', '')
        if not qualname.startswith('PI0FastPolicy'):
            def _targets(self) -> dict:
                return {
                    'target_modules': r'(.*\.language_model\..*\.self_attn\.(q|v)_proj)',
                    'modules_to_save': [],
                }
            PI0FastPolicy._get_default_peft_targets = _targets
            logger.info('Patched PI0FastPolicy._get_default_peft_targets (LM q/v projections).')
    except ImportError:
        pass
    finally:
        _pi0fast_peft_targets_patched = True


# refactor-exempt: verbatim lerobot upstream body with the fix applied
def _patch_pi05_from_pretrained() -> None:
    """
    Load PI05 on CPU (skeleton) then dtype-cast the safetensors state dict.

    `PreTrainedPolicy.from_pretrained` in lerobot 0.6.0 is unchanged: it does
    a full-size CPU init with no meta-device construction and no `torch_dtype`
    handling, so this patch is still needed for a memory-efficient load.

    `transformers.utils.cached_file(path_or_repo_id, filename, **kwargs)` is
    re-verified against transformers 5.5.4: the kwargs passed below
    (cache_dir, force_download, resume_download, proxies, token, revision,
    local_files_only) are all still accepted — `resume_download` is silently
    absorbed as a deprecated kwarg (transformers.utils.hub.cached_files),
    the rest are named parameters — no signature drift.
    """
    global _pi05_from_pretrained_patched
    if _pi05_from_pretrained_patched:
        return
    try:
        import gc
        import torch as _torch
        from lerobot.policies.pi05.modeling_pi05 import PI05Policy
        from safetensors.torch import load_file as _sf_load_file
        from transformers.utils import cached_file as _cached_file

        @classmethod
        def _patched_from_pretrained(
            cls,
            pretrained_name_or_path,
            *,
            config=None,
            strict: bool = True,
            **kwargs,
        ):
            from lerobot.configs.policies import PreTrainedConfig

            torch_dtype = kwargs.get('torch_dtype', None)

            if config is None:
                config = PreTrainedConfig.from_pretrained(
                    pretrained_name_or_path=pretrained_name_or_path, **kwargs
                )

            target_device = getattr(config, 'device', 'cpu') or 'cpu'
            config.device = 'cpu'
            model = cls(config, **kwargs)
            config.device = target_device

            if torch_dtype is not None:
                model.to(dtype=torch_dtype)

            try:
                resolved_file = _cached_file(
                    pretrained_name_or_path,
                    'model.safetensors',
                    cache_dir=kwargs.get('cache_dir'),
                    force_download=kwargs.get('force_download', False),
                    resume_download=kwargs.get('resume_download'),
                    proxies=kwargs.get('proxies'),
                    token=kwargs.get('token'),
                    revision=kwargs.get('revision'),
                    local_files_only=kwargs.get('local_files_only', False),
                )
                state_dict = _sf_load_file(resolved_file)
                if torch_dtype is not None:
                    state_dict = {k: v.to(dtype=torch_dtype) for k, v in state_dict.items()}
            except Exception as exc:
                # Never hand back the randomly-initialized skeleton: on a
                # robot that would silently command untrained actions.
                raise RuntimeError(
                    f'PI05 weights load failed for {pretrained_name_or_path!r}: {exc}'
                ) from exc

            state_dict = model._fix_pytorch_state_dict_keys(state_dict, model.config)
            state_dict = {
                (k if k.startswith('model.') else f'model.{k}'): v
                for k, v in state_dict.items()
            }
            model.load_state_dict(state_dict, strict=strict)
            del state_dict
            gc.collect()

            if target_device and target_device != 'cpu':
                model.model.to(target_device)
                gc.collect()
                if _torch.cuda.is_available():
                    _torch.cuda.empty_cache()

            return model

        PI05Policy.from_pretrained = _patched_from_pretrained
        logger.info(
            'Patched PI05Policy.from_pretrained for efficient CPU/VRAM dtype load.'
        )
    except Exception as e:
        logger.debug(f'Could not patch PI05Policy.from_pretrained: {e}')
    finally:
        _pi05_from_pretrained_patched = True


def apply_conversion_patches() -> None:
    """
    No-op placeholder kept for call-site stability.

    Previously applied `_patch_uint8_quantile_stats` (uint8 overflow
    prevention for RunningQuantileStats.update). lerobot 0.6.0 fixed this
    upstream: `update()` now promotes via
    `np.result_type(batch.dtype, np.float32)` (upstream fix #3697), so the
    patch was removed rather than kept as a dead version gate. Conversion
    call sites still call this function so they don't need a version check.
    """


def _patch_vla_jepa_image_resize() -> None:
    """
    Apply ``resize_images_to`` in VLAJEPAPolicy's training/inference input path.

    Upstream inconsistency (lerobot 0.6.0): ``config.resize_images_to`` is
    honored in ``predict_action`` but NOT in ``_prepare_model_inputs``, whose
    world-model video assembly does ``torch.stack`` over the per-camera
    tensors — multi-camera datasets with heterogeneous resolutions (SOBIT
    HOME: head 480x640, hand 1200x1920) crash with "stack expects each
    tensor to be equal size". Resize every image feature to
    ``resize_images_to`` before the original method runs. Upstreaming
    candidate.
    """
    global _vla_jepa_image_resize_patched
    if _vla_jepa_image_resize_patched:
        return
    try:
        from lerobot.policies.vla_jepa.modeling_vla_jepa import VLAJEPAPolicy

        _orig_prepare = VLAJEPAPolicy._prepare_model_inputs

        def _patched_prepare(self, batch, training):
            target = getattr(self.config, 'resize_images_to', None)
            if target is not None:
                batch = _resize_image_features(
                    batch, list(self.config.image_features.keys()), tuple(target)
                )
            return _orig_prepare(self, batch, training)

        VLAJEPAPolicy._prepare_model_inputs = _patched_prepare
        logger.info(
            'Patched VLAJEPAPolicy._prepare_model_inputs to apply '
            'resize_images_to (heterogeneous camera resolutions).'
        )
    except ImportError:
        pass
    except Exception as e:
        logger.debug(f'Could not patch VLAJEPAPolicy._prepare_model_inputs: {e}')
    finally:
        _vla_jepa_image_resize_patched = True


def _register_ee_relative_steps() -> None:
    """Import the EE step module so its registry names exist before any pipeline JSON loads."""
    global _ee_relative_registered
    if _ee_relative_registered:
        return
    # Always this exact module path: the registry raises on a re-register from another path.
    try:
        import sobits_vla_common.ee_relative_processor  # noqa: F401
    except ImportError:
        return  # no lerobot (fake_policy dry run): there are no pipelines to register into
    _ee_relative_registered = True


def _lerobot_relative_mask(action_names, exclude_joints) -> list:
    """Mirror lerobot's RelativeActionsProcessorStep._build_mask (substring match)."""
    tokens = [str(n).lower() for n in exclude_joints or [] if n]
    if not tokens:
        return [True] * len(action_names)
    return [not any(t in str(n).lower() for t in tokens) for n in action_names]


def _relative_stats_inputs(spec: dict):
    """(joint_mask, ee_groups) for the combined transform the training preprocessor runs."""
    from sobits_vla_common.ee_relative import ee_groups_from_names

    action_names = list(spec['action_names'])
    groups = (ee_groups_from_names(action_names, list(spec['state_names']))
              if spec['ee_relative'] else [])
    if spec['joint_relative']:
        mask = _lerobot_relative_mask(action_names, spec['joint_exclude'])
    else:
        mask = [False] * len(action_names)
    overlap = [action_names[i] for g in groups for i in g.action_idx if mask[i]]
    if overlap:
        raise RuntimeError(
            f'relative_exclude_joints does not cover EE dims {overlap}; lerobot would convert '
            'them per-component on top of the SE(3) step.')
    return mask, groups


def _replace_action_stats(datasets, cfg, spec: dict) -> None:
    """Swap meta.stats['action'] for relative-space stats computed from the raw frames."""
    import numpy as np
    from sobits_vla_common.ee_relative_stats import compute_relative_action_stats

    dataset = datasets[0]
    hf = getattr(dataset, 'hf_dataset', None)
    if hf is None:
        raise RuntimeError(
            f'relative action stats need a single LeRobotDataset, got {type(dataset).__name__}')
    delta = getattr(cfg.policy, 'action_delta_indices', None)
    chunk_size = len(delta) if delta else 1
    mask, groups = _relative_stats_inputs(spec)
    # Same column access as lerobot's compute_relative_action_stats (train split frames).
    stats = compute_relative_action_stats(
        np.array(hf['action'], dtype=np.float32),
        np.array(hf['observation.state'], dtype=np.float32),
        np.array(hf['episode_index']),
        chunk_size, mask, groups)
    # Dims the preprocessor leaves absolute keep the dataset's stats (same scaling as an absolute run).
    ee_dims = {i for g in groups for i in g.action_idx}
    dim = len(stats['mean'])
    keep = [i for i in range(dim) if not (i < len(mask) and mask[i]) and i not in ee_dims]
    orig = dataset.meta.stats.get('action', {})
    for k, v in stats.items():
        if keep and k in orig and np.shape(orig[k]) == np.shape(v) == (dim,):
            v = np.array(v, copy=True)
            v[keep] = np.asarray(orig[k])[keep]
            stats[k] = v
    metas = {id(d.meta): d.meta for d in datasets if d is not None}
    for meta in metas.values():
        meta.stats['action'] = {k: np.asarray(v) for k, v in stats.items()}


def _replace_state_stats(datasets, spec: dict) -> None:
    """Swap meta.stats['observation.state'] for relative-state stats (ee slots = pose records)."""
    import numpy as np
    from sobits_vla_common.ee_relative import ee_groups_from_names, pose_record_key
    from sobits_vla_common.ee_relative_stats import (
        compute_relative_state_stats, record_vs_state_error)

    hf = datasets[0].hf_dataset
    names = list(spec['state_names'])
    groups = ee_groups_from_names(names, names)
    states = np.array(hf['observation.state'], dtype=np.float32)
    records = {g.arm: np.array(hf[pose_record_key(g.arm)], dtype=np.float32) for g in groups}
    gap_m, gap_rad = record_vs_state_error(states, records, np.array(hf['episode_index']), groups)
    logger.info(f'Pose records vs consecutive states: max {gap_m * 1e3:.3f} mm, '
                f'{np.degrees(gap_rad):.3f} deg (deploy rebuilds the record from poses).')
    stats = compute_relative_state_stats(states, records, groups)
    metas = {id(d.meta): d.meta for d in datasets if d is not None}
    for meta in metas.values():
        meta.stats['observation.state'] = {k: np.asarray(v) for k, v in stats.items()}


def _groot_native_relative(preprocessor, postprocessor) -> bool:
    """Report whether GR00T's pack/decode steps apply checkpoint-native relative actions."""
    if any(getattr(s, 'use_relative_action', False) for s in postprocessor.steps):
        return True
    return any(
        callable(getattr(s, '_uses_relative_action_groups', None))
        and s._uses_relative_action_groups() for s in preprocessor.steps)


def _unwrapped(fn):
    return fn.__wrapped__ if getattr(fn, _EE_WRAPPED, False) else fn


def install_ee_relative_training(spec: dict) -> None:
    """
    Patch lerobot_train so relative stats and EE steps apply to this training run.

    spec keys: ee_relative, ee_relative_state, joint_relative (bool), joint_exclude,
    action_names, state_names (list[str]), ee_rotation (str), fps (dataset fps).
    Re-installing replaces the spec.
    """
    import lerobot.scripts.lerobot_train as lt
    from sobits_vla_common.robot_descriptor import ee_rotation_from_names

    _register_ee_relative_steps()
    spec = dict(spec)
    if spec['ee_relative']:
        names_rotation = ee_rotation_from_names(list(spec['action_names']))
        if not names_rotation:
            raise RuntimeError(
                'robot.ee_relative_actions is on but the dataset has no ee.* actions')
        if names_rotation != spec['ee_rotation']:
            raise RuntimeError(
                f'dataset EE rotation {names_rotation!r} != robot.ee_rotation '
                f'{spec["ee_rotation"]!r}')
    if spec['ee_relative'] or spec['joint_relative']:
        _relative_stats_inputs(spec)
    if spec.get('ee_relative_state') and not spec['ee_relative']:
        raise RuntimeError('robot.ee_relative_state needs robot.ee_relative_actions (the action '
                           'step caches the absolute state the actions compose onto).')

    orig_datasets = _unwrapped(lt.make_train_eval_datasets)
    orig_processors = _unwrapped(lt.make_pre_post_processors)

    def make_train_eval_datasets(cfg, *args, **kwargs):
        dataset, eval_dataset = orig_datasets(cfg, *args, **kwargs)
        if spec['ee_relative'] or spec['joint_relative']:
            _replace_action_stats((dataset, eval_dataset), cfg, spec)
            logger.info('Replaced action stats with relative-space stats '
                        f'(ee={spec["ee_relative"]}, joints={spec["joint_relative"]}).')
        if spec.get('ee_relative_state'):
            _replace_state_stats((dataset, eval_dataset), spec)
            logger.info('Replaced observation.state stats with relative-state stats.')
        return dataset, eval_dataset

    def make_pre_post_processors(*args, **kwargs):
        from sobits_vla_common.ee_relative_processor import (
            insert_ee_relative_state_step, insert_ee_relative_steps)

        preprocessor, postprocessor = orig_processors(*args, **kwargs)
        if spec['ee_relative']:
            if _groot_native_relative(preprocessor, postprocessor):
                raise RuntimeError(
                    'robot.ee_relative_actions cannot combine with GR00T native relative actions '
                    '(checkpoint use_relative_action); they ignore relative_exclude_joints.')
            insert_ee_relative_steps(
                preprocessor, postprocessor, spec['action_names'], spec['state_names'])
            logger.info('Inserted SE(3) EE relative/absolute processor steps.')
            if spec.get('ee_relative_state'):
                insert_ee_relative_state_step(preprocessor, spec['state_names'], spec['fps'])
                logger.info('Inserted the EE relative-state step (ee state = pose records).')
        return preprocessor, postprocessor

    for wrapper, orig in ((make_train_eval_datasets, orig_datasets),
                          (make_pre_post_processors, orig_processors)):
        wrapper.__wrapped__ = orig
        setattr(wrapper, _EE_WRAPPED, True)
    lt.make_train_eval_datasets = make_train_eval_datasets
    lt.make_pre_post_processors = make_pre_post_processors


def _register_pi0_newline_step() -> None:
    # Task-only pi05 checkpoints serialize 'pi0_new_line_processor'; lerobot
    # registers it only when the pi0 processor module is imported.
    try:
        import lerobot.policies.pi0.processor_pi0  # noqa: F401
    except ImportError:
        pass


def swap_pi05_state_prompt(preprocessor) -> bool:
    """
    Replace the pi05 state-prompt step with the pi0 newline step, in place.

    Gives openpi's discrete_state_input=False prompt (task + newline, no state).
    Returns True if swapped, False if the pipeline already carries the
    newline step (resume from a task-only checkpoint). Raises otherwise.
    """
    from lerobot.policies.pi0.processor_pi0 import Pi0NewLineProcessor
    from lerobot.policies.pi05.processor_pi05 import Pi05PrepareStateTokenizerProcessorStep

    steps = list(preprocessor.steps)
    idx = [i for i, s in enumerate(steps) if isinstance(s, Pi05PrepareStateTokenizerProcessorStep)]
    if not idx and any(isinstance(s, Pi0NewLineProcessor) for s in steps):
        return False
    if len(idx) != 1:
        raise RuntimeError(
            f'pi05_state_in_prompt=false: expected one pi05 state-prompt step, found {len(idx)}')
    steps[idx[0]] = Pi0NewLineProcessor()
    preprocessor.steps = steps
    return True


def install_pi05_task_only_prompt() -> None:
    """Patch lerobot_train so the pi05 preprocessor builds a task-only prompt (no state)."""
    import lerobot.scripts.lerobot_train as lt

    _register_pi0_newline_step()
    _patch_pin_padded_action_dims()
    orig = lt.make_pre_post_processors

    def make_pre_post_processors(*args, **kwargs):
        preprocessor, postprocessor = orig(*args, **kwargs)
        if swap_pi05_state_prompt(preprocessor):
            logger.info('pi05 prompt: state step replaced by pi0 newline step (task only).')
        return preprocessor, postprocessor

    lt.make_pre_post_processors = make_pre_post_processors


def _patch_pin_padded_action_dims() -> None:
    """
    Keep pi0/pi05 padded action dims on their training path x_pad = t * noise while sampling.

    The flow loss ignores dims past the real action dim (lerobot#5335), so their velocity is
    untrained and Euler drifts them off-distribution into action_in_proj. Here v_pad = x_pad / t.
    """
    global _pin_padded_action_dims_patched, PIN_PAD_DIMS
    import os
    PIN_PAD_DIMS = PIN_PAD_DIMS or os.environ.get('SOBITS_PIN_PAD_DIMS', '0') == '1'
    if _pin_padded_action_dims_patched:
        return
    import contextvars

    import torch
    from lerobot.policies.pi0 import modeling_pi0 as m0
    from lerobot.policies.pi05 import modeling_pi05 as m5

    real_dim = contextvars.ContextVar('sobits_real_action_dim', default=None)

    def wrap_euler(orig_euler):
        def euler_integrate(denoise_fn, noise, num_steps, **kwargs):
            d = real_dim.get()
            if not PIN_PAD_DIMS or d is None or d >= noise.shape[-1]:
                return orig_euler(denoise_fn, noise, num_steps, **kwargs)

            def pinned(x_t, t):
                v = denoise_fn(x_t, t)
                tt = t.to(x_t.dtype).reshape(-1, *([1] * (x_t.ndim - 1)))
                return torch.cat([v[..., :d], (x_t[..., d:] / tt).to(v.dtype)], dim=-1)
            return orig_euler(pinned, noise, num_steps, **kwargs)
        return euler_integrate

    def wrap_sample(orig_sample):
        def sample_actions(self, *args, **kwargs):
            feat = (getattr(self.config, 'output_features', None) or {}).get('action')
            token = real_dim.set(int(feat.shape[0]) if feat is not None else None)
            try:
                return orig_sample(self, *args, **kwargs)
            finally:
                real_dim.reset(token)
        return sample_actions

    for mod, cls in ((m0, m0.PI0Pytorch), (m5, m5.PI05Pytorch)):
        mod.euler_integrate = wrap_euler(mod.euler_integrate)
        cls.sample_actions = wrap_sample(cls.sample_actions)
    _pin_padded_action_dims_patched = True
    logger.info('pin padded action dims: patch installed, active=%s', PIN_PAD_DIMS)


def without_pose_records(features: dict) -> dict:
    """Return *features* without the pose-record keys (POSE_RECORD_PREFIXES)."""
    return {k: v for k, v in features.items() if not k.startswith(POSE_RECORD_PREFIXES)}


def _patch_pose_record_features() -> None:
    """
    Keep pose-record keys (POSE_RECORD_PREFIXES) out of the policy's input/output features.

    lerobot types every observation.* key as STATE and action.* as ACTION, so a dataset with
    conversion ee_actions.pose_records would put them into the policy config and normalizer.
    """
    global _pose_record_features_patched
    if _pose_record_features_patched:
        return
    import lerobot.policies.factory as factory

    orig = factory.dataset_to_policy_features

    factory.dataset_to_policy_features = lambda features: without_pose_records(orig(features))
    _pose_record_features_patched = True


def apply_training_patches() -> None:
    _patch_bool_quantile_normalization()
    _patch_pi05_action_dim_padding()
    _patch_processor_registry()
    _patch_pi0fast_peft_targets()
    _patch_vla_jepa_image_resize()
    _patch_pose_record_features()
    _register_ee_relative_steps()


def apply_deploy_patches() -> None:
    _patch_pi05_action_dim_padding()
    _patch_processor_registry()
    _patch_pi05_from_pretrained()
    _patch_vla_jepa_image_resize()
    _register_ee_relative_steps()
    _register_pi0_newline_step()
    _patch_pin_padded_action_dims()
