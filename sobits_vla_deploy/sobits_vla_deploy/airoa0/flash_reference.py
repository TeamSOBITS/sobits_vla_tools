# Copyright 2026 AI Robot Association (AIRoA)
# SPDX-License-Identifier: Apache-2.0
# Modified by AI Robot Association (AIRoA) in 2026 for openarm-pipeline.
# Derived from openpi (Apache-2.0), revision 215abfb, as vendored in AIRoA-0 at ab9c7ec (`openpi.models.pi0`).
# Modified in 2026 for sobits_vla_deploy: ported from airoa-org/openarm-pipeline
# policy/airoa0_inference/flash_sampler.py; split into reusable steps (same ops,
# same RNG use), optional PA, extra x0 estimate output. Numerics unchanged.
"""FLASH/NUF cold-start sampling on an unmodified AIRoA-0 `Pi0` model.

Reference path for post-trained checkpoints. Every function calls the model's
own methods, so the prefix is built exactly as in post-training.
"""

import jax
import jax.numpy as jnp

from openpi.models import flash
from openpi.models import model as _model
from openpi.models.pi0 import _suffix_mpa_attention_bias, make_attn_mask


def solver_phases(paths, *, levels, buffer_size):
    """Right-align per-slot solver paths into shared decoder evaluations.

    Returns ((pre-step time per slot), (post-step time per slot)) per evaluation;
    a slot with a shorter path keeps its time (zero step) until its steps start.
    """
    paths = flash.flow_substeps(paths, levels=levels, buffer_size=buffer_size)
    count = max(len(p) - 1 for p in paths)
    padded = [(p[0],) * (count - len(p) + 1) + p for p in paths]
    return tuple(
        (tuple(p[i] for p in padded), tuple(p[i + 1] for p in padded))
        for i in range(count)
    )


def update_phase(x, velocity, *, before, after, chunk_size):
    """One Euler step of every slot from its `before` time to its `after` time."""
    times = jnp.repeat(jnp.asarray(before, jnp.float32), chunk_size)
    next_times = jnp.repeat(jnp.asarray(after, jnp.float32), chunk_size)
    return x - (times - next_times)[None, :, None] * velocity


def append_pa(model, prefix_tokens, prefix_mask, kv_cache, pa_token_ids):
    """`Pi0._append_stage_pa`, with the PA token row given instead of a stage id."""
    ids = jnp.asarray(pa_token_ids, dtype=jnp.int32)
    valid = ids != 0
    tokens = model.PaliGemma.llm(ids, method="embed")
    local = valid[:, :, None] & valid[:, None, :]
    cross = valid[:, :, None] & prefix_mask[:, None, :]
    mask = jnp.concatenate([cross, local], axis=-1)
    positions = jnp.sum(prefix_mask, axis=-1)[:, None] + jnp.cumsum(valid, axis=-1) - 1
    ((_, _), cache) = model.PaliGemma.llm(
        [tokens, None], mask=mask, positions=positions, kv_cache=kv_cache
    )
    return (
        jnp.concatenate([prefix_tokens, tokens], axis=1),
        jnp.concatenate([prefix_mask, valid], axis=1),
        cache,
    )


def encode_core(model, observation):
    """Post-training prefix (before any PA) and its KV cache.

    Visual-budget soft gate at its final schedule values, mask-prior log prior
    (unscaled), proprio-history tokens. Returns a dict; `hidden` feeds the stage head.
    """
    obs = _model.preprocess_observation(
        None,
        observation,
        train=False,
        image_keys=model.image_view_names,
        image_baked_padding_by_view=model.image_baked_padding_by_view,
    )
    image_tokens = model._embed_image_tokens_by_name(obs, train=False)
    prompt_tokens = model._embed_prompt_tokens(obs)
    dtype = next(iter(image_tokens.values())).dtype
    beta = jnp.asarray(model.visual_budget_gate_prior_bias_end, dtype=dtype)
    mask_logits = model._compute_visual_budget_mask_logits(
        obs, image_tokens, prompt_tokens, beta=beta
    )
    (gated_image_tokens, _) = model._apply_visual_budget_soft_gate(
        obs,
        image_tokens,
        prompt_tokens,
        beta=beta,
        tau=jnp.asarray(model.visual_budget_gate_tau_end, dtype=dtype),
        gate_floor=jnp.asarray(model.visual_budget_gate_floor_end, dtype=dtype),
        mask_logits_by_name=mask_logits,
    )
    (image_priors, _) = model._compute_visual_budget_mpa_log_priors(
        obs, image_tokens, prompt_tokens, mask_logits_by_name=mask_logits
    )
    (proprio_tokens, proprio_mask) = model._build_proprio_memory_tokens(obs, prompt_tokens)
    (proprio_tokens, proprio_mask, _) = model._apply_temporal_proprio_prefix_gate(
        proprio_tokens, proprio_mask, dtype=dtype
    )
    (prefix_tokens, prefix_mask, prefix_ar_mask) = model._compose_prefix_tokens(
        obs,
        gated_image_tokens,
        prompt_tokens,
        proprio_memory_tokens=proprio_tokens,
        proprio_memory_mask=proprio_mask,
    )
    prefix_prior = model._compose_prefix_mpa_log_prior(
        obs, image_priors, prompt_tokens=prompt_tokens, proprio_memory_tokens=proprio_tokens
    )
    ((hidden, _), kv_cache) = model.PaliGemma.llm(
        [prefix_tokens, None],
        mask=make_attn_mask(prefix_mask, prefix_ar_mask),
        positions=jnp.cumsum(prefix_mask, axis=1) - 1,
    )
    return dict(
        obs=obs,
        prefix_tokens=prefix_tokens,
        prefix_mask=prefix_mask,
        prefix_ar_mask=prefix_ar_mask,
        prefix_prior=prefix_prior,
        hidden=hidden,
        kv_cache=kv_cache,
    )


def encode_prefix(model, observation, pa_token_ids):
    """Prefix KV cache as in post-training, followed by one fixed PA (or none).

    Returns (obs, prefix_mask, kv_cache, prefix_prior).
    """
    core = encode_core(model, observation)
    (obs, prefix_mask, kv_cache, prefix_prior) = (
        core["obs"], core["prefix_mask"], core["kv_cache"], core["prefix_prior"]
    )
    if pa_token_ids is not None:
        (_, prefix_mask, kv_cache) = append_pa(
            model, core["prefix_tokens"], prefix_mask, kv_cache, pa_token_ids
        )
        prefix_prior = jnp.pad(prefix_prior, ((0, 0), (0, pa_token_ids.shape[1])))
    return obs, prefix_mask, kv_cache, prefix_prior


def flash_velocity(model, obs, prefix_mask, kv_cache, prefix_prior, x, time, valid):
    """One decoder evaluation on a single NUF buffer [b, N*C, d] with per-token time."""
    (batch, horizon) = x.shape[:2]
    (chunk, slots) = (model.flash_chunk_size, model.flash_buffer_size)
    logit_bias = _suffix_mpa_attention_bias(prefix_prior, horizon)
    prefix_to_suffix = jnp.broadcast_to(
        prefix_mask[:, None, :], (batch, horizon, prefix_mask.shape[1])
    )
    (suffix_mask, local_positions) = flash.attention(valid, chunk_size=chunk, buffer_size=slots)
    mask = jnp.concatenate([prefix_to_suffix, suffix_mask], axis=-1)
    positions = jnp.sum(prefix_mask, axis=-1)[:, None] + local_positions
    (tokens, _, _, adarms_cond) = model.embed_suffix(obs, x, time)
    tokens = jnp.where(valid[..., None], tokens, 0)
    adarms_cond = jnp.where(valid[..., None], adarms_cond, 0)
    ((_, suffix_out), _) = model.PaliGemma.llm(
        [None, tokens],
        mask=mask,
        positions=positions,
        kv_cache=kv_cache,
        adarms_cond=[None, adarms_cond],
        attn_logit_bias=logit_bias,
    )
    return model.action_out_proj(suffix_out[:, -horizon:])


def refine(model, encoded, x, valid):
    """All trained solver phases on one buffer. Returns (x, x0 estimate of the last phase)."""
    (obs, prefix_mask, kv_cache, prefix_prior) = encoded
    (batch, horizon) = x.shape[:2]
    chunk = model.flash_chunk_size
    phases = solver_phases(
        model.flash_flow_substeps,
        levels=model.flash_flow_times,
        buffer_size=model.flash_buffer_size,
    )
    x0 = x
    for before, after in phases:
        time = jnp.broadcast_to(
            jnp.repeat(jnp.asarray(before, jnp.float32), chunk), (batch, horizon)
        )
        velocity = flash_velocity(model, obs, prefix_mask, kv_cache, prefix_prior, x, time, valid)
        x0 = x - time[..., None] * velocity
        x = update_phase(x, velocity, before=before, after=after, chunk_size=chunk)
    return x, x0


def check_flash(model):
    if not (
        model.flash_enabled
        and model.flash_flow_times is not None
        and model.flash_flow_substeps is not None
    ):
        raise NotImplementedError(
            "Only FLASH (nonuniform levels and substeps) checkpoints are supported"
        )


def cold_start(model, rng, encoded):
    """Reference cold start: N rounds on one prefix encoding (first round: only the
    last chunk valid; then shift left one chunk, fresh noise enters the last slot).
    Returns (final buffer, x0 estimate); the reference policy returns buffer[:, :C]."""
    check_flash(model)
    prefix_mask = encoded[1]
    (batch, horizon) = (prefix_mask.shape[0], model.action_horizon)
    (chunk, slots) = (model.flash_chunk_size, model.flash_buffer_size)
    rngs = jax.random.split(rng, slots)
    x = jax.random.normal(rngs[0], (batch, horizon, model.action_dim))
    x0 = x
    for round_index in range(slots):
        if round_index:
            fresh = jax.random.normal(rngs[round_index], (batch, chunk, model.action_dim))
            x = jnp.concatenate([x[:, chunk:], fresh], axis=1)
        valid = jnp.arange(horizon) >= (slots - 1 - round_index) * chunk
        (x, x0) = refine(model, encoded, x, jnp.broadcast_to(valid, (batch, horizon)))
    return x, x0


def sample_actions(model, rng, observation, pa_token_ids):
    """Reference API: the first action chunk, still normalized [b, C, action_dim]."""
    if not model.stage_pa_conditioning:
        raise NotImplementedError("The reference path needs a PA-conditioned checkpoint")
    check_flash(model)
    encoded = encode_prefix(model, observation, pa_token_ids)
    (x, _) = cold_start(model, rng, encoded)
    return x[:, : model.flash_chunk_size]
