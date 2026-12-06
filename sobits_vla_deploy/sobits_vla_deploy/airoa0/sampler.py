"""AIRoA-0 action sampling for the training-only release (AIRoA-0 commit ab9c7ec).

Post-trained FLASH/NUF checkpoints: `sample_nuf_cold` is numerically identical to
AIRoA's reference (openarm-pipeline, see flash_reference.py). Our additions:
standard 10-step flow sampler (pretrained checkpoint), stage head + EMA PA
selection, steady-state streaming. See README.md for every assumption.
"""

from __future__ import annotations

import dataclasses
import json
import pathlib
from collections.abc import Callable, Mapping, Sequence

import jax
import jax.numpy as jnp
import numpy as np
from flax import nnx

from openpi import transforms as _transforms
from openpi.models import model as _model
from openpi.models import pi0 as _pi0
from openpi.models import pi0_config as _pi0_config
from openpi.models import tokenizer as _tokenizer
from openpi.shared import normalize as _normalize
from openpi.shared.proprio_frequency import resampling_plan

from . import flash_reference as ref

# Pretrained model_config.json lists only the architecture. These complete it so the
# prefix equals post-training step 0 (seed tau 0.805, floor 0.1, attention prior off).
PRETRAINED_DEFAULTS = dict(
    action_horizon=32,
    visual_budget_gate_tau_start=0.805,
    visual_budget_gate_tau_end=0.805,
    visual_budget_mpa_tau=0.805,
    visual_budget_gate_floor=0.1,
    visual_budget_gate_floor_end=0.1,
    visual_budget_s2_alpha_warmup_steps=500,
    visual_budget_gate_keep_ratio_base=0.9,
    visual_budget_gate_keep_ratio_wrist=0.9,
)
HISTORY_INTERVAL_S = 0.1  # reference server grid; training samples 5..15 Hz
PROMPT_FORMATS = ("pi05", "stage_pa")


def _tuples(value):
    if isinstance(value, list):
        return tuple(_tuples(v) for v in value)
    if isinstance(value, dict):
        return {k: _tuples(v) for k, v in value.items()}
    return value


def load_model(checkpoint_dir, dtype="bfloat16", overrides: dict | None = None):
    """Returns (model, config, meta) from `model_config.json` + `params/`.

    bfloat16 casts every array at restore, as the reference does (fits 12 GB).
    """
    root = pathlib.Path(checkpoint_dir).expanduser()
    raw = json.loads((root / "model_config.json").read_text())
    fields = {k: _tuples(v) for k, v in raw["model_fields"].items()}
    pretrained = "visual_budget_mpa_tau" not in fields
    if pretrained:
        fields = {**PRETRAINED_DEFAULTS, **fields}
    fields.update({k: _tuples(v) for k, v in (overrides or {}).items()})
    if dtype not in ("bfloat16", "float32"):
        raise ValueError("dtype must be bfloat16 or float32")
    fields["dtype"] = dtype
    config = _pi0_config.Pi0Config(**fields)
    params = _model.restore_params(root / "params", dtype=jnp.dtype(dtype))
    model = build_model(config, params)
    meta = {k: v for k, v in raw.items() if k != "model_fields"}
    norm = root / "norm_stats.json"
    meta.update(
        variant="pretrained" if pretrained else "post_trained",
        checkpoint_dir=str(root),
        norm_stats_path=str(norm) if norm.exists() else None,
    )
    return model, config, meta


def build_model(config, params):
    abstract = nnx.eval_shape(config.create, jax.random.key(0))
    graphdef, state = nnx.split(abstract)
    from flax import traverse_util

    expected = set(traverse_util.flatten_dict(state.to_pure_dict()))
    got = set(traverse_util.flatten_dict(params))
    if expected != got:
        raise ValueError(f"param mismatch: missing {sorted(expected - got)[:5]}, extra {sorted(got - expected)[:5]}")
    state.replace_by_pure_dict(params)
    return nnx.merge(graphdef, state)


# ---------------------------------------------------------------- normalization
class Normalizer:
    """Quantile normalization (pi05 => `use_quantile_norm=True`), as in training."""

    def __init__(self, path, use_quantiles: bool = True):
        path = pathlib.Path(path)
        self.norm_stats = _normalize.load(path if path.is_dir() else path.parent)
        self.use_quantiles = use_quantiles
        self.state_dim = len(self.norm_stats["state"].mean)
        self.action_dim = len(self.norm_stats["actions"].mean)
        self._normalize = _transforms.Normalize(self.norm_stats, use_quantiles=use_quantiles)
        self._unnormalize = _transforms.Unnormalize(
            {"actions": self.norm_stats["actions"]}, use_quantiles=use_quantiles
        )

    def normalize_state(self, state):
        return self._normalize({"state": np.asarray(state, np.float32)})["state"]

    def normalize_actions(self, actions):
        return self._normalize({"actions": np.asarray(actions, np.float32)})["actions"]

    def unnormalize_actions(self, actions):
        """[..., >=action_dim] model output -> [..., action_dim] physical actions."""
        out = self._unnormalize({"actions": np.asarray(actions, np.float32)})["actions"]
        return out[..., : self.action_dim]


# ---------------------------------------------------------------- observation
def history_window(past: Sequence[tuple[float, np.ndarray]], now: float, *, slots: int,
                   state_dim: int, interval: float = HISTORY_INTERVAL_S):
    """(history [slots, d], mask, age_s) newest first from (t, state) of earlier queries:
    per grid point the latest earlier state at most `interval` older, each once."""
    history = np.zeros((slots, state_dim), np.float32)
    mask = np.zeros(slots, bool)
    ages = np.zeros(slots, np.float32)
    plan = resampling_plan([t for t, _ in past], now, interval=interval, slots=slots,
                           count=slots, interpolate=False)
    for slot, entry in enumerate(plan):
        if entry is not None:
            history[slot], mask[slot], ages[slot] = past[entry[0]][1], True, entry[3]
    return history, mask, ages


class HistoryBuffer:
    """Per-episode (t, state) log of earlier queries; `reset` at episode start."""

    def __init__(self, slots, state_dim, keep=64, interval=HISTORY_INTERVAL_S):
        self.slots, self.state_dim, self.keep, self.interval = slots, state_dim, keep, interval
        self.past: list[tuple[float, np.ndarray]] = []

    def reset(self):
        self.past = []

    def window(self, now):
        if self.past and now <= self.past[-1][0]:
            self.past = []  # clock went backwards: new history
        return history_window(self.past, now, slots=self.slots, state_dim=self.state_dim,
                              interval=self.interval)

    def add(self, now, state):
        self.past = (self.past + [(float(now), np.asarray(state, np.float32))])[-self.keep:]


def _history_arrays(history, slots, state_dim):
    if history is None:
        return (np.zeros((slots, state_dim), np.float32), np.zeros(slots, bool),
                np.zeros(slots, np.float32))
    if isinstance(history, tuple) and len(history) == 3 and np.ndim(history[0]) == 2:
        h, m, a = history
        return np.asarray(h, np.float32), np.asarray(m, bool), np.asarray(a, np.float32)
    entries = list(history) + [None] * (slots - len(history))
    if len(entries) != slots:
        raise ValueError(f"at most {slots} history entries")
    h = np.zeros((slots, state_dim), np.float32)
    m = np.zeros(slots, bool)
    a = np.zeros(slots, np.float32)
    for i, e in enumerate(entries):
        if e is not None:
            h[i], m[i], a[i] = np.asarray(e[0], np.float32), True, float(e[1])
    if np.any(a[m] <= 0) or np.any(np.diff(a[m]) <= 0):
        raise ValueError("History must be strictly past, newest first")
    return h, m, a


@dataclasses.dataclass
class ObservationBuilder:
    """Training input transforms for one sample (`post_training.data` / `language`)."""

    config: _pi0_config.Pi0Config
    normalizer: Normalizer
    prompt_format: str | None = None  # None: stage_pa if PA-conditioned else pi05

    def __post_init__(self):
        from post_training.data import ResizeWithMask
        from post_training.language import StagePrefix, tokenizer_for

        fmt = self.prompt_format or ("stage_pa" if self.config.stage_pa_conditioning else "pi05")
        if fmt not in PROMPT_FORMATS:
            raise ValueError(f"prompt_format must be one of {PROMPT_FORMATS}")
        if self.config.stage_pa_conditioning and fmt != "stage_pa":
            raise ValueError("PA-conditioned checkpoints were trained with the stage_pa prompt")
        self.prompt_format = fmt
        if fmt == "stage_pa":
            prompt = StagePrefix(tokenizer_for(self.config.max_token_len))
        else:
            prompt = _transforms.TokenizePrompt(
                _tokenizer.PaligemmaTokenizer(self.config.max_token_len),
                discrete_state_input=self.config.discrete_state_input,
            )
        self._inputs = [
            _transforms.Normalize(self.normalizer.norm_stats, use_quantiles=self.normalizer.use_quantiles),
            ResizeWithMask(),
            prompt,
            _transforms.PadStatesAndActions(self.config.action_dim),
        ]
        self.slots = len(self.config.temporal_proprio_history_lags)

    def __call__(self, images: Mapping[str, np.ndarray], state, prompt: str, history=None):
        from post_training.data import rgb_uint8

        views = self.config.image_view_names
        present = {v: rgb_uint8(images[v]) for v in views if v in images}
        if not present:
            raise ValueError(f"need at least one of {views}")
        reference = next(iter(present.values()))
        data = {
            "image": {v: present.get(v, np.zeros_like(reference)) for v in views},
            "image_mask": {v: np.bool_(v in present) for v in views},
            "state": np.asarray(state, np.float32),
            "prompt": prompt,
        }
        if data["state"].shape != (self.normalizer.state_dim,):
            raise ValueError(f"state must have shape ({self.normalizer.state_dim},)")
        if self.config.use_temporal_proprio_memory:
            h, m, a = _history_arrays(history, self.slots, self.normalizer.state_dim)
            data.update(state_history=np.where(m[:, None], h, 0.0).astype(np.float32),
                        state_history_mask=m, state_history_age=np.where(m, a, 0.0).astype(np.float32))
        for transform in self._inputs:
            data = transform(data)
        batched = jax.tree.map(lambda v: np.asarray(v)[None], data)
        # jnp.asarray as the reference does: float64 normalization results become float32.
        return jax.tree.map(jnp.asarray, _model.Observation.from_dict(batched))


def make_observation(images, state, prompt, history, config, *, normalizer, prompt_format=None):
    """One observation (batch 1) exactly as the training data pipeline produces it."""
    return ObservationBuilder(config, normalizer, prompt_format)(images, state, prompt, history)


def stack_observations(observations):
    return jax.tree.map(lambda *x: jnp.concatenate(x, axis=0), *observations)


# ---------------------------------------------------------------- PA / stage
def pa_token_row(config, *, stage=None, pa_text=None, width=None):
    """Checkpoint PA row for `stage`, or `pa_text` encoded as " <PA>\\nAction: "."""
    from post_training.language import stage_tokens, tokenizer_for

    rows = np.asarray(config.stage_pa_token_ids, np.int32) if config.stage_pa_token_ids else None
    if pa_text is None:
        if rows is None:
            raise ValueError("this checkpoint has no PA rows; pass pa_text")
        return rows[stage or 0]
    width = width or (rows.shape[1] if rows is not None else 40)
    return np.asarray(stage_tokens(tokenizer_for(width), [pa_text], width)[0], np.int32)


class StageEMA:
    """EMA of stage probabilities over queries; argmax picks the PA row."""

    def __init__(self, num_classes, decay=0.5):
        self.num_classes, self.decay = num_classes, decay
        self.ema = None

    def reset(self):
        self.ema = None

    def update(self, probs):
        probs = np.asarray(probs, np.float64)
        self.ema = probs if self.ema is None else self.decay * self.ema + (1 - self.decay) * probs
        return np.argmax(self.ema, axis=-1)


# ---------------------------------------------------------------- sampler
@dataclasses.dataclass
class NufBufferState:
    """Buffer after the last query (normalized space, [B, N*C, 32]); None = cold."""

    x: np.ndarray | jax.Array | None = None


class Airoa0Sampler:
    """Jitted samplers. Actions are normalized [B, H, 32]; use Normalizer to map back.

    attention_prior_strength: Budget-S2 alpha; default 1 (post-trained, end of
    warmup) or 0 (pretrained, which has no attention prior).
    """

    def __init__(self, model, config, meta=None, *, attention_prior_strength=None,
                 stage_ema_decay=0.5):
        self.config, self.meta = config, dict(meta or {})
        pretrained = self.meta.get("variant") == "pretrained"
        self.alpha = float((0.0 if pretrained else 1.0) if attention_prior_strength is None
                           else attention_prior_strength)
        self.graphdef, self.state = nnx.split(model)
        self.model = model
        self.stage = StageEMA(config.stage_num_classes, stage_ema_decay) if config.stage_num_classes else None
        g = self.graphdef
        self._cold = jax.jit(lambda s, rng, obs, pa: self._cold_impl(nnx.merge(g, s), rng, obs, pa))
        self._steady = jax.jit(lambda s, rng, obs, pa, x: self._steady_impl(nnx.merge(g, s), rng, obs, pa, x))
        self._standard = jax.jit(
            lambda s, rng, obs, pa, n: self._standard_impl(nnx.merge(g, s), rng, obs, pa, n),
            static_argnums=(4,))
        self._stage_logits = jax.jit(lambda s, obs: self._stage_impl(nnx.merge(g, s), obs))
        self._velocity = jax.jit(
            lambda s, obs, pa, x, t, valid: self._velocity_impl(nnx.merge(g, s), obs, pa, x, t, valid))

    # -- jitted bodies
    def _cold_impl(self, model, rng, obs, pa):
        return ref.cold_start(model, rng, ref.encode_prefix(model, obs, pa))

    def _steady_impl(self, model, rng, obs, pa, x):
        encoded = ref.encode_prefix(model, obs, pa)
        chunk = model.flash_chunk_size
        fresh = jax.random.normal(rng, (x.shape[0], chunk, model.action_dim))
        x = jnp.concatenate([x[:, chunk:], fresh], axis=1)
        valid = jnp.ones(x.shape[:2], bool)
        return ref.refine(model, encoded, x, valid)

    def _standard_velocity(self, model, encoded, x, t):
        core, prefix_tokens, prefix_mask, kv, prior = encoded
        tokens, mask, ar, adarms = model.embed_suffix(core["obs"], x, t)
        return model._run_prefix_suffix_pass(
            prefix_tokens, prefix_mask, core["prefix_ar_mask"], tokens, mask, ar, adarms,
            prefix_key_log_prior=prior, prefix_key_log_prior_strength=self.alpha,
            prefix_kv_cache=kv)

    def _encode_standard(self, model, obs, pa):
        core = ref.encode_core(model, obs)
        tokens, mask, kv, prior = core["prefix_tokens"], core["prefix_mask"], core["kv_cache"], core["prefix_prior"]
        if pa is not None:
            tokens, mask, kv = ref.append_pa(model, tokens, mask, kv, pa)
            prior = jnp.pad(prior, ((0, 0), (0, pa.shape[1])))
        return core, tokens, mask, kv, prior

    def _standard_impl(self, model, rng, obs, pa, num_steps):
        encoded = self._encode_standard(model, obs, pa)
        batch = obs.state.shape[0]
        noise = jax.random.normal(rng, (batch, model.action_horizon, model.action_dim))
        dt = -1.0 / num_steps

        def step(i, x):
            t = jnp.full((batch,), 1.0 + i * dt, jnp.float32)
            return x + dt * self._standard_velocity(model, encoded, x, t)

        return jax.lax.fori_loop(0, num_steps, step, noise)

    def _stage_impl(self, model, obs):
        core = ref.encode_core(model, obs)
        return model._stage_logits(core["hidden"], core["prefix_mask"], core["obs"].state)

    def _velocity_impl(self, model, obs, pa, x, t, valid):
        if t.ndim == 2:  # NUF buffer
            return ref.flash_velocity(model, *ref.encode_prefix(model, obs, pa), x, t, valid)
        return self._standard_velocity(model, self._encode_standard(model, obs, pa), x, t)

    # -- PA selection
    def _pa(self, pa_tokens, batch):
        if pa_tokens is None:
            return None
        pa = jnp.asarray(np.asarray(pa_tokens, np.int32))
        return jnp.broadcast_to(pa[None], (batch, pa.shape[-1])) if pa.ndim == 1 else pa

    def pa_for(self, observation, stage=None, pa_tokens=None, use_stage_head=False):
        """PA rows [B, L]: explicit tokens > explicit stage > stage head + EMA > stage 0."""
        batch = observation.state.shape[0]
        if pa_tokens is not None:
            return self._pa(pa_tokens, batch)
        if not self.config.stage_pa_token_ids:
            return None
        rows = np.asarray(self.config.stage_pa_token_ids, np.int32)
        if stage is None and use_stage_head and self.stage is not None:
            stage = self.stage.update(self.predict_stage(observation)[1])
        stage = np.broadcast_to(np.asarray(0 if stage is None else stage), (batch,))
        return jnp.asarray(rows[stage])

    def predict_stage(self, observation):
        """(logits, probs) [B, K] from the observation-only stage head (PA not seen)."""
        if self.config.stage_num_classes == 0:
            raise ValueError("checkpoint has no stage head")
        logits = np.asarray(self._stage_logits(self.state, observation), np.float64)
        probs = np.exp(logits - logits.max(-1, keepdims=True))
        return logits, probs / probs.sum(-1, keepdims=True)

    # -- public samplers
    def sample_standard(self, rng, observation, num_steps=10, *, pa_tokens=None, stage=None,
                        use_stage_head=False):
        """Standard flow matching: Euler t=1 -> 0, dt=-1/num_steps. [B, H, 32]."""
        if self.config.flash_enabled:
            raise ValueError("NUF checkpoints were not trained for a uniform clock; use sample_nuf_cold")
        pa = self.pa_for(observation, stage, pa_tokens, use_stage_head)
        return self._standard(self.state, rng, observation, pa, int(num_steps))

    def sample_nuf_cold(self, rng, observation, *, pa_tokens=None, stage=None,
                        use_stage_head=False, full_horizon=False):
        """Reference cold start. Returns the first chunk [B, C, 32] (reference output) or,
        with full_horizon, [B, N*C, 32]: later chunks are x0 estimates of the last phase."""
        pa = self.pa_for(observation, stage, pa_tokens, use_stage_head)
        x, x0 = self._cold(self.state, rng, observation, pa)
        return x0 if full_horizon else x[:, : self.config.flash_chunk_size]

    def stream_init(self):
        return NufBufferState(None)

    def stream_step(self, rng, observation, buffer_state: NufBufferState,
                    reanchor_fn: Callable | None = None, *, pa_tokens=None, stage=None,
                    use_stage_head=False):
        """One query, one executed chunk [B, C, 32]. Cold buffer => reference cold start.

        Steady state: shift one chunk, fresh noise in the last slot, one pass of the
        trained solver phases. `reanchor_fn(chunks [B, (N-1)*C, 32], levels)` maps the
        carried (normalized, partly noisy) chunks to the new query's gripper frames.
        """
        pa = self.pa_for(observation, stage, pa_tokens, use_stage_head)
        chunk = self.config.flash_chunk_size
        if buffer_state is None or buffer_state.x is None:
            x, _ = self._cold(self.state, rng, observation, pa)
        else:
            x = buffer_state.x
            if reanchor_fn is not None:
                carried = np.asarray(x[:, chunk:])
                levels = tuple(self.config.flash_flow_times[:-1])
                x = jnp.concatenate([x[:, :chunk], jnp.asarray(reanchor_fn(carried, levels))], 1)
            x, _ = self._steady(self.state, rng, observation, pa, x)
        return x[:, :chunk], NufBufferState(x)

    def velocity(self, observation, x, t, valid=None, *, pa_tokens=None, stage=None):
        """Single decoder evaluation (tests). t [B] (standard) or [B, H] with valid (NUF)."""
        pa = self.pa_for(observation, stage, pa_tokens)
        x = jnp.asarray(x, jnp.float32)
        t = jnp.asarray(t, jnp.float32)
        if t.ndim == 2 and valid is None:
            valid = jnp.ones(t.shape, bool)
        return self._velocity(self.state, observation, pa, x, t, valid)


def first_chunk_reference(model, rng, observation, pa_tokens):
    """Unjitted call into the reference sampler (for parity tests)."""
    return ref.sample_actions(model, rng, jax.tree.map(jnp.asarray, observation), pa_tokens)
