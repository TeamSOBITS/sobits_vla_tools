# AIRoA-0 inference (JAX, no ROS)

Action sampling for AIRoA-0. The public release (`airoa-org/AIRoA-0`, commit
`ab9c7ec`) only supports training. Run this inside the AIRoA-0 venv
(`~/airoa0/venv`). It imports `openpi.*` and `post_training.*` from that
checkout and calls private `Pi0` methods, so keep AIRoA-0 pinned to `ab9c7ec`.
The local checkout is at `ab9c7ec` with a clean tree, which is the commit the
reference below was tested at.

## Files

- `flash_reference.py`: FLASH/NUF cold-start sampler, ported from AIRoA's
  reference inference `airoa-org/openarm-pipeline`
  `policy/airoa0_inference/flash_sampler.py` (Apache-2.0, AIRoA). The original
  header is kept. The code is split into steps, the PA is optional and there is
  an extra x0 output. The operations, their order and the RNG use are unchanged.
- `sampler.py` contains:
  - `load_model`
  - `Normalizer`
  - `ObservationBuilder` / `make_observation`
  - `HistoryBuffer`
  - `pa_token_row`
  - `StageEMA`
  - `Airoa0Sampler`
- `serve.py`: HTTP policy server (`POST /infer`, `/reset`, `GET /metadata`; AIRoA's
  protocol plus an optional `prompt` key) on `Airoa0Sampler`, used by the deploy node's
  `model.airoa0` backend.
- `serve_openpi.py`: the same protocol for stock openpi pi0.5 YUBI checkpoints
  (`airoa-org/yubi-real2sim`, its own openpi venv), for `model.airoa0.layout: yubi16`.
- `tests/verify_sampler.py`: tests for velocity consistency, parity with the
  reference, observation-builder parity, sanity checks, latency and VRAM.

## What comes from where

**Post-trained FLASH checkpoints (`examples/orange_pyramid`)** follow the reference
exactly. `Airoa0Sampler.sample_nuf_cold(rng, obs, stage=0)` returns the same
actions as `openarm-pipeline Policy.infer(..., seed)` when given the same inputs
and seed. The tests measure a max abs diff of 0.0. The reference works as follows:

- **Prompt.** `"Task: <task_instruction>\nState: <11 bins>\nCurrent subtask:"`
  (`StagePrefix`), then one fixed PA row `" <PA>\nAction: "`. The PA comes from
  `stage_pa_token_ids`, stage 0 by default. The stage head is not used.
- **Normalization.** Quantile normalization q01/q99 → [-1, 1], with no clipping,
  for both state and actions. pi05 sets `use_quantile_norm=True`.
- **Inputs.** `ResizeWithMask` (PIL letterbox to 224 plus a validity mask), then
  the baked padding mask from `image_baked_padding_by_view`. State and history
  are zero-padded to 32.
- **Visual-budget gate.** Uses its end-of-schedule values: `tau_end`,
  `floor_end`, `prior_bias_end`. The mask-prior attention bias is at full
  strength (alpha = 1). Proprio memory tokens are on.
- **Cold-start rounds.** Each call runs N = 2 rounds. Levels are (0.1, 1.0) and
  substeps are ((0.1, 0), (1, 0.7, 0.1)), right-aligned into 2 shared
  evaluations. Round 1 has only the far slot valid. Then the buffer shifts and
  fresh noise enters the last slot. Only the first 8-action chunk is returned.

**Our additions.** These are kept separate from the reference path.

1. **`sample_standard`: standard 10-step flow sampler** for `pretrained/` (no
   FLASH, stage or memory; H = 32). Euler integration goes from t = 1 to t = 0
   with dt = -1/10 (time steps t = 1.0 … 0.1). It uses the same prefix code as
   the reference plus `Pi0._run_prefix_suffix_pass` with the prefix KV cache.
2. **Stage head and EMA PA selection.** `predict_stage(obs)` uses
   `Pi0._stage_logits` on the last valid prefix hidden state + padded state,
   before the PA, as in training. `StageEMA(decay)` keeps an EMA of the softmax
   probabilities and takes the argmax as the PA row. Enable it with
   `use_stage_head=True`. It costs one extra prefix pass (≈78 ms).
3. **Steady-state streaming.** `stream_init()` and
   `stream_step(rng, obs, state, reanchor_fn)`. The first step is the reference
   cold start, and the buffer is kept. Each later step does the following:
   - calls `reanchor_fn(carried [B, (N-1)·C, 32] normalized, levels=(0.1,))` on
     the carried chunks;
   - shifts the buffer by one chunk;
   - adds fresh noise in the far slot;
   - runs one pass of the trained solver phases;
   - executes slot 0.
4. **`sample_nuf_cold(..., full_horizon=True)`** returns 16 actions. The first
   chunk is the reference output. The far chunk is the x0 estimate from its last
   evaluation, `x - t·v` at t = 0.7.
5. **`Airoa0Sampler.velocity(...)`** runs one decoder evaluation. It is used by
   the tests.

## Velocity-consistency proof

`tests/verify_sampler.py` runs the original `Pi0.compute_training_objective`. It
patches `preprocess_observation` to `train=False`, which turns off augmentation
(white balance strength is already 0). It records the noisy actions x_t, the
times t, the suffix validity, the predicted velocity and the stage logits. The
sampler is then evaluated at the same (x_t, t, observation, stage label).

| case | dtype | max \|Δv\| | max \|v\| |
|---|---|---|---|
| tiny pretrained-style, step 0 (α=0) / end (α=1), training KV path | f32 CPU | 0.0 / 0.0 | 3.46 |
| same, training monolithic path | f32 CPU | 9.5e-7 / 1.4e-6 | 3.46 |
| tiny post-trained (stage PA, memory, NUF C2/N2), both cold-start buffers | f32 CPU | ≤1.0e-6 (stage logits 4.8e-7) | 3.0 |
| real `pretrained/`, B=2, step 0 and end, training KV path | bf16 GPU | 0.0 | 9.7 |
| same, training monolithic path | bf16 GPU | 0.0625 / 0.031 (≈1 bf16 ulp at 8–16) | 9.7 |
| real `orange_pyramid`, B=2, buffers count=1 / count=2 | bf16 GPU | 0.016 / 0.0625 (stage logits 0.0) | 13.3 |

For non-NUF models, training runs prefix and suffix in one pass unless
`OPENPI_TRAIN_PREFIX_KV_CACHE=1` is set. The math is the same either way; the
small bf16 differences come from summation order. NUF training packs both
cold-start buffers into one suffix, while inference evaluates one buffer. The
masks make the two equal, and the remaining differences are bf16 rounding.

## Conventions (confirmed by the coordinator)

- **State, 11 dims.** Right gripper position (0–2) and 6D rotation (3–8), both
  in the left-gripper frame, then the openings (9, 10).
- **Action, 20 dims.**
  - Left: xyz (0–2) and 6D rotation (3–8).
  - Right: xyz (9–11) and 6D rotation (12–17).
  - Openings (18, 19).
  - Each pose is the TCP target relative to that arm's TCP at the query, at 20 Hz.
- **6D rotation.** The first two columns of R (col0, then col1). Decode with
  Gram-Schmidt.
- **Gripper opening.** In rad, 0 closed, ≈0.785 open.
- **TCP.** hand_root + 0.088 m along x.
- **Images.** Raw 640×480 RGB, letterboxed to 224×168. The 28 px bands at top
  and bottom are masked, both by `ResizeWithMask` and by the baked padding.

## Assumptions (ranked by risk to zero-shot behaviour)

1. **Prompt for `pretrained/`.** The pretraining code is not released.
   `prompt_format="pi05"` (default) is what the released code applies to a
   non-stage model: upstream `TokenizePrompt`,
   `"Task: <text>, State: <bins>;\nAction: "` with `<text>` cleaned
   (`_`→space, newlines removed). The paper says the instruction is the task OR
   a subtask, so pass either one as `prompt`. The alternative is
   `prompt_format="stage_pa"`: the post-training StagePrefix format plus an
   appended PA (`pa_tokens=pa_token_row(cfg, pa_text=...)`, row width 40). The
   pretrained model never saw that format in released code.
2. **Gate settings for `pretrained/`.** `model_config.json` lists only the
   architecture. We use tau 0.805 (the "seed-checkpoint tau" that the
   post-training config copies), gate floor 0.1 (post-training's starting floor)
   and attention prior off (α=0). This matches post-training step 0, and the
   paper says only post-trained models add the attention prior. The base view
   is kept but masked, as in the default post-training config. Masked tokens
   change nothing.
3. **State/action space and normalization for `pretrained/`.** The checkpoint
   has no `norm_stats.json`. Following the brief, we use orange_pyramid's
   (state 11 / action 20, H = 32). Pretraining may have used different
   statistics or embodiments.
4. **Steady-state streaming has never been run by AIRoA.**
   - Every reference request is a cold start.
   - The count=2 buffer is seen in training, but only for chunks taken from the
     same observation.
   - It assumes exactly C = 8 actions run between queries.
   - Re-anchoring a 10%-noisy normalized chunk is the harness's job and is
     approximate.
   Use the cold start unless streaming is evaluated.
5. **Stage EMA decay** defaults to 0.5. The paper does not give a value. On
   synthetic gray images the stage head is saturated at stage 0
   (probs [1.0, 0.0]).
6. **Proprio history.** We take the slots from the states of earlier queries on
   a 0.1 s grid (`HistoryBuffer`, reference rule): newest first, the latest
   earlier state at most 0.1 s older, each state used once, true ages. Training
   drew rates of 5–15 Hz and 0–10 slots (25 % dropout), so a slower client gets
   fewer slots, which is in-distribution. `history=None` masks all slots.
7. **Schedule end.** Post-trained weights are assumed to be at or past
   `schedule_steps` (floor 0.02, α = 1), as in the reference. These are EMA
   weights.
8. **dtype.** All params are cast to bf16 at restore, as in the reference and
   upstream openpi. Training kept f32 master weights but ran its matmuls in bf16.
9. **Other image sizes.** Non-640×480 images get a different letterbox.
   `image_baked_padding_by_view` still masks the 28 px bands.

## Differences found before the reference arrived (now resolved in its favour)

- **Cold-start RNG.** I had planned zeros for the invalid slot and a different
  noise split. Now: full-horizon noise from `split(rng, N)[0]`, then fresh noise
  per round.
- **Precision.** I had planned mixed precision (PaliGemma bf16, heads f32). Now:
  everything bf16.
- **Buffer attention mask.** I had planned the non-packed
  `make_attn_mask`/cumsum path. It gives identical masks and positions. Now:
  `flash.attention` directly.
- **PA selection.** I had planned the stage head + EMA as the default. Now:
  fixed PA, stage 0; the stage head is optional.
- **Schedule values.** I had planned `_interpolate_schedule_value` at
  step ≥ end. Now: `*_end` fields directly (equivalent).
- **Returned actions.** I had planned to return 16 actions (x0 for the far
  chunk). Now: 8 by default, 16 optional.
- **History source.** I had planned to build history from a robot state log.
  Now: states of earlier queries on a 0.1 s grid. A log can still be passed as
  `history`.
- **Input transforms.** I had planned to reimplement ResizeWithMask and
  StagePrefix. Now: the repo transforms are imported; parity is exact (diff 0).

## Results (RTX 3080 Ti, bf16, B = 1, after jit)

- **Latency.**
  - `pretrained` standard sampler (10 steps, H = 32): 142 ms.
  - orange cold query (2 rounds × 2 evaluations): 112 ms.
  - orange steady query: 103 ms.
  - stage head: +78 ms.
  - observation builder (PIL resize + tokenizer): 9 ms.
- **VRAM.** JAX peak 7.15 / 7.18 GB; nvidia-smi peak 9.2 GB (includes the BFC
  pool and the CUDA context).
- **Sanity, orange.** Gray images, mean state, first chunk:
  - 6D column norms 0.996–1.000, |col0·col1| < 0.01;
  - rotation from identity 0.3–3.3°;
  - translations 6–11 mm;
  - max step jump 4 mm;
  - grippers 0.37–0.48 rad.
- **Sanity, pretrained.** Same inputs, H = 32:
  - norms 0.994–1.004;
  - rotation 2–16°;
  - translations ≤ 9.7 cm;
  - max step jump 15 mm;
  - grippers 0.36–0.42.

## Rerun

```sh
docker exec -it jazzy_sobit_home_2_moveit_ws bash -ic 'source ~/airoa0/venv/bin/activate && cd /tmp && \
  env -u PYTHONPATH python ~/colcon_ws/src/sobits_vla_tools/sobits_vla_deploy/sobits_vla_deploy/airoa0/tests/verify_sampler.py all'
```

The parts are `cpu`, `obs`, `gpu-pretrained` and `gpu-orange`. Set
`JAX_PLATFORMS=cpu` for `cpu`. `env -u PYTHONPATH` keeps ROS's Python 3.12
paths out of the 3.11 venv. Without the reference clone at
`~/airoa0/ref_openarm_policy` (or `AIROA0_REF_POLICY`), the parity checks with
the external reference are skipped.

## Minimal use

```python
import sys; sys.path.insert(0, ".../sobits_vla_deploy/sobits_vla_deploy")
import jax
from airoa0 import sampler as S

model, cfg, meta = S.load_model("~/airoa0/weights/examples/orange_pyramid")
norm = S.Normalizer(meta["norm_stats_path"])
build = S.ObservationBuilder(cfg, norm)
hist = S.HistoryBuffer(10, norm.state_dim)
smp = S.Airoa0Sampler(model, cfg, meta)

obs = build({"left_wrist_0_rgb": L, "right_wrist_0_rgb": R}, state, meta["task_instruction"], hist.window(t))
hist.add(t, state)
actions = norm.unnormalize_actions(smp.sample_nuf_cold(jax.random.key(seed), obs, stage=0)[0])  # [8, 20]
```
