"""Verification for the AIRoA-0 sampler (run in the AIRoA-0 venv).

  JAX_PLATFORMS=cpu python verify_sampler.py cpu       # tiny float32 models, exactness
  python verify_sampler.py gpu-pretrained              # real weights, bf16
  python verify_sampler.py gpu-orange                  # real weights, bf16
  python verify_sampler.py all                         # each part in its own process

Env: AIROA0_WEIGHTS (default ~/airoa0/weights), AIROA0_REF_POLICY (openarm-pipeline
policy/ folder, default ~/airoa0/ref_openarm_policy).
"""

import contextlib
import dataclasses
import json
import os
import pathlib
import subprocess
import sys
import threading
import time

os.environ.setdefault("XLA_PYTHON_CLIENT_PREALLOCATE", "false")
HERE = pathlib.Path(__file__).resolve()
sys.path.insert(0, str(HERE.parents[2]))  # .../sobits_vla_deploy (package parent of airoa0)
WEIGHTS = pathlib.Path(os.environ.get("AIROA0_WEIGHTS", "~/airoa0/weights")).expanduser()
REF_POLICY = pathlib.Path(os.environ.get("AIROA0_REF_POLICY", "~/airoa0/ref_openarm_policy")).expanduser()
ORANGE = WEIGHTS / "examples/orange_pyramid"
PRETRAINED = WEIGHTS / "pretrained"
TASK = "Stack four oranges into a pyramid."
RESULTS = {}


def report(key, value):
    RESULTS[key] = value
    print(f"[result] {key}: {json.dumps(value, default=float)}", flush=True)


# ---------------------------------------------------------------- shared helpers
def lazy():
    import jax
    import jax.numpy as jnp
    import numpy as np
    from flax import nnx

    from airoa0 import sampler as S
    from openpi.models import model as _model
    from openpi.models.pi0 import Pi0

    return jax, jnp, np, nnx, S, _model, Pi0


@contextlib.contextmanager
def patched(obj, name, value):
    old = getattr(obj, name)
    setattr(obj, name, value)
    try:
        yield
    finally:
        setattr(obj, name, old)


def training_capture(model, rng, obs, actions, train_step, total=20000, kv_env=False):
    """Run the ORIGINAL compute_training_objective (eval preprocessing) and record
    its noisy actions, flow times, suffix validity, predicted velocity, stage logits."""
    jax, jnp, np, nnx, S, _model, Pi0 = lazy()
    graphdef, state = nnx.split(model)
    orig_pre, orig_pass = _model.preprocess_observation, Pi0._run_prefix_suffix_pass
    orig_suffix, orig_stage = Pi0.embed_suffix, Pi0._stage_logits

    def fn(state, rng, obs, actions):
        rec = {}
        m = nnx.merge(graphdef, state)

        def pre(rng, observation, *, train=False, **kw):  # no augmentation: eval mode
            return orig_pre(rng, observation, train=False, **kw)

        def run(self, pt, pm, par, st, sm, sar, ad, **kw):
            out = orig_pass(self, pt, pm, par, st, sm, sar, ad, **kw)
            rec.update(v=out, valid=sm)
            return out

        def suffix(self, o, x, t, **kw):
            rec.update(x=x, t=t)
            return orig_suffix(self, o, x, t, **kw)

        def stage(self, h, pm, s):
            out = orig_stage(self, h, pm, s)
            rec["stage_logits"] = out
            return out

        with patched(_model, "preprocess_observation", pre), patched(Pi0, "_run_prefix_suffix_pass", run), \
                patched(Pi0, "embed_suffix", suffix), patched(Pi0, "_stage_logits", stage):
            m.compute_training_objective(rng, obs, actions, train_step=train_step, total_train_steps=total,
                                         action_dim_mask=jnp.arange(32) < 20)
        return rec

    prev = os.environ.get("OPENPI_TRAIN_PREFIX_KV_CACHE")
    os.environ["OPENPI_TRAIN_PREFIX_KV_CACHE"] = "1" if kv_env else ""
    try:
        return jax.tree.map(np.asarray, jax.jit(fn)(state, rng, obs, actions))
    finally:
        if prev is None:
            os.environ.pop("OPENPI_TRAIN_PREFIX_KV_CACHE")
        else:
            os.environ["OPENPI_TRAIN_PREFIX_KV_CACHE"] = prev


def with_training_fields(obs, config, labels):
    jax, jnp, np, *_ = lazy()
    batch = obs.state.shape[0]
    extra = {}
    if config.stage_num_classes:
        extra["stage_label"] = np.asarray(labels, np.int32)
    if config.pa_aux_loss_weight:
        n = config.pa_aux_max_token_len
        extra.update(pa_input_tokens=np.full((batch, n), 2, np.int32),
                     pa_target_tokens=np.full((batch, n), 3, np.int32),
                     pa_loss_mask=np.arange(n)[None].repeat(batch, 0) < 4)
    return dataclasses.replace(obs, **extra)


def velocity_check(name, sampler, model, config, obs, labels, train_step, kv_env=False, seed=11):
    """Max |v_train - v_sampler| over valid action tokens at the training (x_t, t)."""
    jax, jnp, np, *_ = lazy()
    batch = obs.state.shape[0]
    actions = np.zeros((batch, config.action_horizon, 32), np.float32)
    actions[..., :20] = np.random.default_rng(seed).normal(size=(batch, config.action_horizon, 20)) * 0.5
    rec = training_capture(model, jax.random.key(seed), with_training_fields(obs, config, labels), actions,
                           train_step, kv_env=kv_env)
    stage = np.asarray(labels) if config.stage_num_classes else None
    out = {}
    if config.flash_enabled:
        horizon = config.action_horizon
        diffs, scale = [], 0.0
        for j in range(config.flash_buffer_size):
            sl = slice(j * horizon, (j + 1) * horizon)
            valid = rec["valid"][:, sl]
            v = np.asarray(sampler.velocity(obs, rec["x"][:, sl], rec["t"][:, sl], valid, stage=stage))
            d = np.abs(v - rec["v"][:, sl])[valid]
            diffs.append(float(d.max()))
            scale = max(scale, float(np.abs(rec["v"][:, sl][valid]).max()))
        out.update(max_abs_diff_per_cold_buffer=diffs, max_abs_v=scale)
    else:
        v = np.asarray(sampler.velocity(obs, rec["x"], rec["t"], stage=stage))
        out.update(max_abs_diff=float(np.abs(v - rec["v"]).max()), max_abs_v=float(np.abs(rec["v"]).max()),
                   t=rec["t"].tolist())
    if "stage_logits" in rec:
        mine = sampler.predict_stage(obs)[0]
        out["stage_logit_max_abs_diff"] = float(np.abs(mine - rec["stage_logits"]).max())
    report(name, out)
    return out


def rot_stats(a6):
    import numpy as np

    c0, c1 = a6[..., 0:3], a6[..., 3:6]
    n0, n1 = np.linalg.norm(c0, axis=-1), np.linalg.norm(c1, axis=-1)
    x = c0 / n0[..., None]
    y = c1 - (x * c1).sum(-1, keepdims=True) * x
    y = y / np.linalg.norm(y, axis=-1, keepdims=True)
    z = np.cross(x, y)
    trace = x[..., 0] + y[..., 1] + z[..., 2]
    angle = np.degrees(np.arccos(np.clip((trace - 1) / 2, -1, 1)))
    return dict(col0_norm=[float(n0.min()), float(n0.max())], col1_norm=[float(n1.min()), float(n1.max())],
                col_dot_absmax=float(np.abs((c0 * c1).sum(-1)).max()),
                angle_deg_first=float(angle[0]), angle_deg_last=float(angle[-1]), angle_deg_max=float(angle.max()))


def action_stats(actions):
    """actions [H, 20] physical: left xyz 0-2, rot 3-8, right xyz 9-11, rot 12-17, grips 18-19."""
    import numpy as np

    out = {}
    for arm, (t, r) in {"left": (slice(0, 3), slice(3, 9)), "right": (slice(9, 12), slice(12, 18))}.items():
        tr = actions[:, t]
        out[arm] = dict(trans_norm_m_first=float(np.linalg.norm(tr[0])), trans_norm_m_last=float(np.linalg.norm(tr[-1])),
                        trans_absmax_m=float(np.abs(tr).max()),
                        max_step_jump_m=float(np.linalg.norm(np.diff(tr, axis=0), axis=-1).max()) if len(tr) > 1 else 0.0,
                        rot=rot_stats(actions[:, r]))
    g = actions[:, 18:20]
    out["gripper"] = dict(min=float(g.min()), max=float(g.max()),
                          max_step_jump=float(np.abs(np.diff(g, axis=0)).max()) if len(g) > 1 else 0.0)
    out["finite"] = bool(np.isfinite(actions).all())
    return out


class VramPoll:
    def __init__(self):
        self.peak, self._stop = 0, False
        self.t = threading.Thread(target=self._run, daemon=True)
        self.t.start()

    def _run(self):
        while not self._stop:
            try:
                used = subprocess.run(["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"],
                                      capture_output=True, text=True).stdout.split()[0]
                self.peak = max(self.peak, int(used))
            except Exception:
                pass
            time.sleep(0.2)

    def stop(self):
        self._stop = True
        return self.peak


def timed(fn, reps=10):
    import numpy as np

    out = fn()
    import jax

    jax.block_until_ready(out)
    ts = []
    for _ in range(reps):
        t0 = time.perf_counter()
        jax.block_until_ready(fn())
        ts.append(time.perf_counter() - t0)
    return dict(median_ms=1e3 * float(np.median(ts)), min_ms=1e3 * float(np.min(ts)), max_ms=1e3 * float(np.max(ts)))


def real_inputs(config, normalizer, seed=0, with_history=True):
    import numpy as np

    rng = np.random.default_rng(seed)
    images = {v: rng.integers(0, 256, (480, 640, 3), dtype=np.uint8) for v in ("left_wrist_0_rgb", "right_wrist_0_rgb")}
    q01, q99 = normalizer.norm_stats["state"].q01, normalizer.norm_stats["state"].q99
    state = rng.uniform(q01, q99).astype(np.float32)
    history = None
    if with_history and config.use_temporal_proprio_memory:
        history = [(rng.uniform(q01, q99), 0.1 * (k + 1)) if k != 2 else None for k in range(6)]
    return images, state, history


# ---------------------------------------------------------------- CPU part
def tiny_config(post_trained):
    from openpi.models.pi0_config import Pi0Config

    common = dict(paligemma_variant="dummy", action_expert_variant="dummy", siglip_variant="mu/14",
                  dtype="float32", max_token_len=64, visual_budget_gate_hidden_dim=8,
                  visual_budget_gate_tau_start=0.805, visual_budget_gate_tau_end=0.805, visual_budget_mpa_tau=0.805,
                  visual_budget_gate_keep_ratio_base=0.9, visual_budget_gate_keep_ratio_wrist=0.9,
                  visual_budget_s2_alpha_warmup_steps=500)
    if not post_trained:  # pretrained-style: base view masked, floor 0.1, no extras
        return Pi0Config(**common, action_horizon=6, visual_budget_gate_floor=0.1, visual_budget_gate_floor_end=0.1)
    return Pi0Config(**common, action_horizon=4, base_view_names=(),
                     visual_budget_gate_floor=0.1, visual_budget_gate_floor_end=0.02,
                     visual_budget_gate_prior_bias_start=0.175, visual_budget_gate_prior_bias_end=0.175,
                     image_baked_padding_by_view={"left_wrist_0_rgb": (28, 28, 0, 0), "right_wrist_0_rgb": (28, 28, 0, 0)},
                     use_temporal_proprio_memory=True, temporal_proprio_history_lags=tuple(range(1, 11)),
                     temporal_hidden_dim=8, proprio_frequency_enabled=True, flash_enabled=True, flash_chunk_size=2,
                     flash_buffer_size=2, flash_flow_times=(0.1, 1.0), flash_flow_substeps=((0.1, 0.0), (1.0, 0.7, 0.1)),
                     stage_num_classes=2, stage_pa_conditioning=True, stage_pa_token_ids=((5, 6, 7, 0), (8, 9, 0, 0)),
                     pa_aux_loss_weight=0.01, pa_aux_max_token_len=8)


def tiny_model(config, seed):
    """Random init, every parameter perturbed (zero-init AdaRMS gates would hide the prefix)."""
    jax, jnp, np, nnx, *_ = lazy()
    model = config.create(jax.random.key(seed))
    state = nnx.state(model, nnx.Param)
    leaves, treedef = jax.tree.flatten(state)
    keys = jax.random.split(jax.random.key(seed + 1), len(leaves))
    leaves = [x + 0.05 * jax.random.normal(k, x.shape, x.dtype) for x, k in zip(leaves, keys)]
    nnx.update(model, jax.tree.unflatten(treedef, leaves))
    return model


def tiny_obs(config, batch, seed):
    jax, jnp, np, nnx, S, _model, _ = lazy()
    rng = np.random.default_rng(seed)
    views = config.image_view_names
    images = {v: rng.uniform(-1, 1, (batch, 224, 224, 3)).astype(np.float32) for v in views}
    masks = {v: np.array([not v.startswith("base")] * batch) for v in views}
    valid = {v: np.ones((batch, 224, 224), bool) for v in views}
    for v in views:
        valid[v][:, :28] = valid[v][:, -28:] = False
    tokens = rng.integers(1, 200, (batch, config.max_token_len)).astype(np.int32)
    lengths = rng.integers(10, 40, batch)
    tmask = np.arange(config.max_token_len)[None] < lengths[:, None]
    extra = {}
    if config.use_temporal_proprio_memory:
        hmask = np.arange(10)[None] < np.array([[4], [0]])[:batch]
        extra = dict(state_history=np.where(hmask[..., None], rng.normal(size=(batch, 10, 32)), 0).astype(np.float32),
                     state_history_mask=hmask,
                     state_history_age=np.where(hmask, 0.1 * (np.arange(10) + 1), 0).astype(np.float32))
    state = np.zeros((batch, 32), np.float32)
    state[:, :11] = rng.uniform(-1, 1, (batch, 11))
    return _model.Observation(images=images, image_masks=masks, image_valid_masks=valid, state=state,
                              tokenized_prompt=np.where(tmask, tokens, 0), tokenized_prompt_mask=tmask, **extra)


def part_cpu():
    jax, jnp, np, nnx, S, _model, Pi0 = lazy()
    report("backend", jax.default_backend())
    # (i) pretrained-style: standard sampler velocity == training velocity
    cfg = tiny_config(False)
    model = tiny_model(cfg, 3)
    obs = tiny_obs(cfg, 2, 0)
    for step, alpha in ((0, 0.0), (20000, 1.0)):
        smp = S.Airoa0Sampler(model, cfg, {"variant": "pretrained"}, attention_prior_strength=alpha)
        for kv in (False, True):
            velocity_check(f"cpu_f32_pretrained_style_step{step}_{'kvcache' if kv else 'monolithic'}",
                           smp, model, cfg, obs, None, step, kv_env=kv)
    smp = S.Airoa0Sampler(model, cfg, {"variant": "pretrained"})
    a = np.asarray(smp.sample_standard(jax.random.key(0), obs))
    report("cpu_standard_sample", dict(shape=list(a.shape), finite=bool(np.isfinite(a).all())))
    # (ii) post-trained: stage PA (forced label), proprio memory, NUF cold-start buffers
    cfg = tiny_config(True)
    model = tiny_model(cfg, 5)
    obs = tiny_obs(cfg, 2, 1)
    smp = S.Airoa0Sampler(model, cfg, {"variant": "post_trained"})
    for labels in ([0, 1], [1, 0]):
        velocity_check(f"cpu_f32_post_trained_labels{labels}", smp, model, cfg, obs, labels, 20000)
    # reference parity (tiny): our cold start == openarm-pipeline sample_actions
    pa = np.asarray(cfg.stage_pa_token_ids)[[0, 1]]
    ours = np.asarray(smp.sample_nuf_cold(jax.random.key(4), obs, pa_tokens=pa))
    out = {"ours_vs_vendored_ref": float(np.abs(ours - np.asarray(S.first_chunk_reference(model, jax.random.key(4), obs, jnp.asarray(pa)))).max())}
    if (REF_POLICY / "airoa0_inference").exists():
        sys.path.insert(0, str(REF_POLICY))
        from airoa0_inference import flash_sampler as upstream

        theirs = np.asarray(upstream.jit_sampler(model)(jax.random.key(4), obs, jnp.asarray(pa)))
        out["ours_vs_openarm_pipeline"] = float(np.abs(ours - theirs).max())
    report("cpu_reference_parity_first_chunk", out)
    # streaming smoke: cold then steady, re-anchor hook called with carried chunks
    calls = []
    st = smp.stream_init()
    for k in range(3):
        chunk, st = smp.stream_step(jax.random.key(10 + k), obs, st,
                                    reanchor_fn=lambda c, lv: (calls.append((c.shape, lv)), c)[1], stage=[0, 0])
    full = np.asarray(smp.sample_nuf_cold(jax.random.key(4), obs, pa_tokens=pa, full_horizon=True))
    report("cpu_stream", dict(chunk_shape=list(np.shape(chunk)), reanchor_calls=[(list(s), list(l)) for s, l in calls],
                              full_horizon_shape=list(full.shape),
                              full_first_chunk_equals_cold=float(np.abs(full[:, :2] - ours).max())))
    ema = S.StageEMA(2, 0.5)
    ids = [int(ema.update(np.array([[p, 1 - p]]))[0]) for p in (0.9, 0.2, 0.2, 0.2)]
    report("cpu_stage_ema_sequence", ids)
    part_obs_parity()


def part_obs_parity():
    """Our observation builder vs reference Policy.observation and the pi05 transform chain."""
    jax, jnp, np, nnx, S, _model, _ = lazy()
    from openpi import transforms
    from openpi.models.pi0_config import Pi0Config
    from openpi.models.tokenizer import PaligemmaTokenizer
    from post_training.data import ResizeWithMask

    raw = json.loads((ORANGE / "model_config.json").read_text())
    cfg = Pi0Config(**{k: S._tuples(v) for k, v in raw["model_fields"].items()})
    norm = S.Normalizer(ORANGE / "norm_stats.json")
    images, state, history = real_inputs(cfg, norm, seed=3)
    h, m, a = S._history_arrays(history, 10, 11)
    ours = S.make_observation(images, state, TASK, (h, m, a), cfg, normalizer=norm)
    out = {}
    if (REF_POLICY / "airoa0_inference").exists():
        sys.path.insert(0, str(REF_POLICY))
        from airoa0_inference.policy import Policy

        pol = Policy.__new__(Policy)  # only the input transforms; no model needed
        from post_training.language import StagePrefix, tokenizer_for

        pol.config, pol.task, pol.history_slots, pol.state_dim = cfg, TASK, 10, 11
        pol._inputs = [transforms.Normalize(norm.norm_stats, use_quantiles=True), ResizeWithMask(),
                       StagePrefix(tokenizer_for(cfg.max_token_len)), transforms.PadStatesAndActions(32)]
        theirs = Policy.observation(pol, images, state, h, m, a)
        diff = jax.tree.map(lambda x, y: float(np.abs(np.asarray(x, np.float64) - np.asarray(y, np.float64)).max()),
                            ours, jax.tree.map(np.asarray, theirs))
        flat = {jax.tree_util.keystr(k): v for k, v in jax.tree_util.tree_flatten_with_path(diff)[0]}
        out["orange_vs_reference_policy_max_abs"] = max(flat.values())
        out["orange_vs_reference_policy_nonzero_fields"] = {k: v for k, v in flat.items() if v}
    ids = [int(t) for t in np.asarray(ours.tokenized_prompt[0]) if t]
    out["orange_prompt_decoded"] = PaligemmaTokenizer(200)._tokenizer.decode(ids)
    # pi05 (pretrained) chain, written out independently
    pcfg = Pi0Config(**S.PRETRAINED_DEFAULTS)
    ours_p = S.make_observation(images, state, TASK, None, pcfg, normalizer=norm)
    data = {"image": {v: images.get(v, np.zeros_like(images["left_wrist_0_rgb"])) for v in pcfg.image_view_names},
            "image_mask": {v: np.bool_(v in images) for v in pcfg.image_view_names}, "state": state, "prompt": TASK}
    for t in [transforms.Normalize(norm.norm_stats, use_quantiles=True), ResizeWithMask(),
              transforms.TokenizePrompt(PaligemmaTokenizer(200), discrete_state_input=True), transforms.PadStatesAndActions(32)]:
        data = t(data)
    exp = jax.tree.map(jnp.asarray, _model.Observation.from_dict(jax.tree.map(lambda v: np.asarray(v)[None], data)))
    diff = jax.tree.map(lambda x, y: float(np.abs(np.asarray(x, np.float64) - np.asarray(y, np.float64)).max()), ours_p, exp)
    out["pretrained_vs_pi05_chain_max_abs"] = max(jax.tree.leaves(diff))
    ids = [int(t) for t in np.asarray(ours_p.tokenized_prompt[0]) if t]
    out["pretrained_prompt_decoded"] = PaligemmaTokenizer(200)._tokenizer.decode(ids)
    out["valid_rows_per_view"] = {k: int(v[0].any(-1).sum()) for k, v in ours.image_valid_masks.items()}
    report("obs_builder_parity", out)


# ---------------------------------------------------------------- GPU parts
def part_gpu_pretrained():
    jax, jnp, np, nnx, S, _model, _ = lazy()
    poll = VramPoll()
    model, cfg, meta = S.load_model(PRETRAINED)
    norm = S.Normalizer(ORANGE / "norm_stats.json")
    report("pretrained_config", dict(action_horizon=cfg.action_horizon, views=list(cfg.image_view_names),
                                     tau=cfg.visual_budget_gate_tau_end, floor=cfg.visual_budget_gate_floor_end))
    images, state, _ = real_inputs(cfg, norm, seed=1)
    obs2 = S.stack_observations([S.make_observation(images, state, TASK, None, cfg, normalizer=norm),
                                 S.make_observation(*real_inputs(cfg, norm, seed=2)[:2], "Pick up the orange.", None, cfg,
                                                    normalizer=norm)])
    for step, alpha in ((0, 0.0), (20000, 1.0)):
        smp = S.Airoa0Sampler(model, cfg, meta, attention_prior_strength=alpha)
        for kv in (False, True):
            velocity_check(f"gpu_bf16_pretrained_step{step}_{'kvcache' if kv else 'monolithic'}", smp, model, cfg,
                           obs2, None, step, kv_env=kv)
    jax.clear_caches()
    smp = S.Airoa0Sampler(model, cfg, meta)
    gray = {v: np.full((480, 640, 3), 128, np.uint8) for v in ("left_wrist_0_rgb", "right_wrist_0_rgb")}
    mean_state = norm.norm_stats["state"].mean.astype(np.float32)
    obs = S.make_observation(gray, mean_state, TASK, None, cfg, normalizer=norm)
    acts = norm.unnormalize_actions(np.asarray(smp.sample_standard(jax.random.key(0), obs))[0])
    report("pretrained_sanity_gray_meanstate_H32", action_stats(acts))
    report("pretrained_actions_first_last", dict(first=acts[0].round(4).tolist(), last=acts[-1].round(4).tolist()))
    report("pretrained_latency_standard_10step_H32", timed(lambda: smp.sample_standard(jax.random.key(0), obs)))
    builder = S.ObservationBuilder(cfg, norm)  # reuse: building it loads the tokenizer
    report("pretrained_obs_builder_ms", 1e3 * timed_host(lambda: builder(gray, mean_state, TASK, None)))
    report("pretrained_vram", dict(jax_peak_gb=jax.devices()[0].memory_stats()["peak_bytes_in_use"] / 1e9,
                                   nvidia_smi_peak_mib=poll.stop()))


def timed_host(fn, reps=5):
    fn()
    t0 = time.perf_counter()
    for _ in range(reps):
        fn()
    return (time.perf_counter() - t0) / reps


def part_gpu_orange():
    jax, jnp, np, nnx, S, _model, _ = lazy()
    poll = VramPoll()
    model, cfg, meta = S.load_model(ORANGE)
    norm = S.Normalizer(ORANGE / "norm_stats.json")
    smp = S.Airoa0Sampler(model, cfg, meta)
    task = meta["task_instruction"]
    obs_list = []
    for seed in (1, 2):
        images, state, history = real_inputs(cfg, norm, seed=seed)
        obs_list.append(S.make_observation(images, state, task, history, cfg, normalizer=norm))
    obs2 = S.stack_observations(obs_list)
    velocity_check("gpu_bf16_orange_cold_buffers_labels[0,1]", smp, model, cfg, obs2, [0, 1], 20000)
    jax.clear_caches()
    # reference parity on the real weights: identical returned (unnormalized) actions
    images, state, history = real_inputs(cfg, norm, seed=5)
    h, m, a = S._history_arrays(history, 10, 11)
    out = {}
    if (REF_POLICY / "airoa0_inference").exists():
        sys.path.insert(0, str(REF_POLICY))
        from airoa0_inference.policy import Policy

        pol = Policy(model, cfg, norm.norm_stats, task=task, pa_tokens=cfg.stage_pa_token_ids[0])
        for seed in (0, 7):
            theirs = pol.infer(images, state, h, m, a, seed=seed)
            obs = S.make_observation(images, state, task, (h, m, a), cfg, normalizer=norm)
            ours = norm.unnormalize_actions(np.asarray(smp.sample_nuf_cold(jax.random.key(seed), obs, stage=0))[0])
            out[f"seed{seed}_max_abs_diff"] = float(np.abs(ours - theirs).max())
        del pol
        jax.clear_caches()
    report("orange_reference_parity_actions", out)
    gray = {v: np.full((480, 640, 3), 128, np.uint8) for v in ("left_wrist_0_rgb", "right_wrist_0_rgb")}
    mean_state = norm.norm_stats["state"].mean.astype(np.float32)
    obs = S.make_observation(gray, mean_state, task, None, cfg, normalizer=norm)
    report("orange_stage_probs_gray", smp.predict_stage(obs)[1].round(4).tolist())
    for stage in (0, 1):
        full = norm.unnormalize_actions(np.asarray(smp.sample_nuf_cold(jax.random.key(0), obs, stage=stage,
                                                                       full_horizon=True))[0])
        report(f"orange_sanity_gray_meanstate_stage{stage}_first_chunk", action_stats(full[:8]))
        report(f"orange_sanity_gray_meanstate_stage{stage}_full16_x0est", action_stats(full))
    report("orange_actions_first_last", dict(first=full[0].round(4).tolist(), last=full[7].round(4).tolist()))
    st = smp.stream_init()
    chunks = []
    for k in range(4):
        c, st = smp.stream_step(jax.random.key(k), obs, st, stage=0)
        chunks.append(norm.unnormalize_actions(np.asarray(c)[0]))
    seq = np.concatenate(chunks)
    report("orange_stream_4_queries_same_obs", action_stats(seq))
    report("orange_latency_cold_query", timed(lambda: smp.sample_nuf_cold(jax.random.key(0), obs, stage=0)))
    report("orange_latency_steady_query", timed(lambda: smp.stream_step(jax.random.key(0), obs, st, stage=0)[0]))
    report("orange_latency_stage_head", timed(lambda: smp._stage_logits(smp.state, obs)))
    builder = S.ObservationBuilder(cfg, norm)  # reuse: building it loads the tokenizer
    report("orange_obs_builder_ms", 1e3 * timed_host(lambda: builder(gray, mean_state, task, None)))
    report("orange_vram", dict(jax_peak_gb=jax.devices()[0].memory_stats()["peak_bytes_in_use"] / 1e9,
                               nvidia_smi_peak_mib=poll.stop()))


def main():
    part = sys.argv[1] if len(sys.argv) > 1 else "all"
    if part == "all":
        env = dict(os.environ)
        rc = 0
        for p, extra in (("cpu", {"JAX_PLATFORMS": "cpu"}), ("gpu-pretrained", {}), ("gpu-orange", {})):
            rc |= subprocess.call([sys.executable, str(HERE), p], env={**env, **extra})
        sys.exit(rc)
    {"cpu": part_cpu, "obs": part_obs_parity, "gpu-pretrained": part_gpu_pretrained, "gpu-orange": part_gpu_orange}[part]()
    print(json.dumps(RESULTS, indent=1, default=float))


if __name__ == "__main__":
    main()
