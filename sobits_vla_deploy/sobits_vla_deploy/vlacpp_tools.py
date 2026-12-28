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
`vla_vlacpp`: prepare and verify a checkpoint for the vla.cpp backend (no ROS).

export  LeRobot checkpoint (or LoRA adapter repo) -> GGUF with identity stats
record  LeRobot's prediction on a fixed input -> probe .npz, with its latency
check   the same input through a running vla-server -> error and latency

record and check are separate runs, so the two models never share the GPU.
"""

import argparse
from importlib import import_module
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from time import perf_counter
from types import SimpleNamespace

import numpy as np
from sobits_vla_common.lerobot_compat import apply_deploy_patches
from sobits_vla_common.policy_registry import get_entry
from sobits_vla_deploy.policy_loader import PolicyLoader
from sobits_vla_deploy.vlacpp_client import VlaCppClient
from sobits_vla_deploy.vlacpp_policy import supported_policy_id, VlaCppPolicy
import torch

RTC_DELAY, RTC_EXECUTED = 3, 5
# Guidance used by both record and check.
RTC = {'execution_horizon': 10, 'max_guidance_weight': 10.0, 'schedule': 'EXP'}


def _loader(repo_id: str, device: str = 'cpu', rtc: bool = False) -> PolicyLoader:
    config = json.loads(Path(PolicyLoader._fetch_model_file(repo_id, 'config.json')).read_text())
    class_path = get_entry(config['type']).class_path
    supported_policy_id(class_path)
    return PolicyLoader(
        model_repo_id=repo_id, policy_class_path=class_path, model_device=device,
        model_use_amp=False, model_dataset_repo_id='', rtc_enabled=rtc,
        rtc_execution_horizon=RTC['execution_horizon'],
        rtc_max_guidance_weight=RTC['max_guidance_weight'],
        rtc_prefix_attention_schedule=RTC['schedule'], rtc_inference_delay=RTC_DELAY,
        rtc_debug=False, control_hz=10.0)


def identity_config(config: dict) -> dict:
    """Return the config.json that makes the converters bake no normalization."""
    # The pi05 converter only accepts QUANTILES; identity_stats() cancels it there.
    mode = 'QUANTILES' if config['type'] == 'pi05' else 'IDENTITY'
    return {**config, 'normalization_mapping': {k: mode for k in ('VISUAL', 'STATE', 'ACTION')}}


def identity_stats(config: dict) -> dict:
    """Return a stats.json whose mean/std and q01/q99 transforms are both the identity."""
    dims = {'observation.state': config['input_features']['observation.state']['shape'][0],
            'action': config['output_features']['action']['shape'][0]}
    return {key: {'mean': [0.0] * n, 'std': [1.0] * n, 'q01': [-1.0] * n, 'q99': [1.0] * n}
            for key, n in dims.items()}


def _stage_checkpoint(repo_id: str, stage: Path) -> dict:
    """Put model.safetensors (LoRA merged) and an identity config.json in `stage`."""
    loader = _loader(repo_id)
    if loader._is_peft_adapter_repo(repo_id):
        module, name = loader.policy_class_path.rsplit('.', 1)
        loader._create_policy(getattr(import_module(module), name), None).save_pretrained(stage)
        config = json.loads((stage / 'config.json').read_text())
    else:
        weights = Path(loader._fetch_model_file(repo_id, 'model.safetensors')).resolve()
        (stage / 'model.safetensors').symlink_to(weights)
        config = json.loads(Path(loader._fetch_model_file(repo_id, 'config.json')).read_text())
    config = identity_config(config)
    (stage / 'config.json').write_text(json.dumps(config))
    return config


def export(args: argparse.Namespace) -> int:
    script_dir = Path(args.vlacpp_src).expanduser() / 'scripts'
    out = Path(args.out).expanduser().resolve()
    with tempfile.TemporaryDirectory(prefix='vlacpp-export-', dir=args.tmp_dir) as tmp:
        stage = Path(tmp)
        config = _stage_checkpoint(args.repo_id, stage)
        command = [sys.executable, str(script_dir / f'convert_{config["type"]}_to_gguf.py'),
                   '--ckpt', str(stage), '--out', str(out)]
        if config['type'] == 'pi05':
            (stage / 'stats.json').write_text(json.dumps(identity_stats(config)))
            command += ['--dataset-stats', str(stage / 'stats.json')]
        subprocess.run(command, check=True)
    print(f'{out}: {out.stat().st_size / 1e9:.2f} GB. Serve it with: vla-server {out} '
          '--bind tcp://127.0.0.1:5555')
    return 0


def _observation(config, preprocessor, seed: int) -> dict:
    """Synthetic frames (smooth, so the .npz stays small) and a state near the dataset mean."""
    rng = np.random.default_rng(seed)
    obs = {}
    for key, feature in config.input_features.items():
        shape = tuple(feature.shape)
        if len(shape) == 3:
            y, x = np.mgrid[0:shape[1], 0:shape[2]]
            waves = [np.sin(x / rng.uniform(20, 90) + y / rng.uniform(20, 90)) for _ in range(3)]
            obs[key] = np.uint8(127.5 + 120 * np.stack(waves, -1))
        elif key == 'observation.state':
            stats = next((s._tensor_stats[key] for s in preprocessor.steps
                          if key in (getattr(s, '_tensor_stats', None) or {})), {})
            mean, std = (np.asarray(stats.get(k, fill)) for k, fill in (('mean', 0.), ('std', 1.)))
            obs[key] = np.float32(mean + 0.5 * std * rng.uniform(-1, 1, shape))
    return obs


def _timed(run, repeats: int, cuda: bool):
    times = []
    for _ in range(repeats + 1):
        start = perf_counter()
        result = run()
        if cuda:
            torch.cuda.synchronize()
        times.append(1000 * (perf_counter() - start))
    return result, float(np.median(times[1:] or times))


def record(args: argparse.Namespace) -> int:
    from sobits_vla_common.lerobot_adapter import prepare_observation_for_inference
    loader = _loader(args.repo_id, args.device, rtc=True)
    bundle = loader.load_policy([], [])
    policy, config = bundle.policy, bundle.policy.config
    torch.manual_seed(args.seed)
    noise = torch.randn(1, config.chunk_size, config.max_action_dim)
    observation = _observation(config, bundle.preprocessor, args.seed)
    cuda = args.device.startswith('cuda')
    with torch.no_grad():
        batch = bundle.preprocessor(prepare_observation_for_inference(
            observation, torch.device(args.device), task=args.task))

        def run(**kwargs):
            return policy.predict_action_chunk(dict(batch), noise=noise.to(args.device), **kwargs)

        plain, plain_ms = _timed(run, args.repeats, cuda)
        prefix = plain[0, RTC_EXECUTED:].float()
        guided, guided_ms = _timed(
            lambda: run(inference_delay=RTC_DELAY, prev_chunk_left_over=prefix),
            args.repeats, cuda)
    cpu = {k: v.cpu() if isinstance(v, torch.Tensor) else v for k, v in batch.items()}
    policy_id = supported_policy_id(loader.policy_class_path)
    request = VlaCppPolicy(type(policy), policy_id, config, None).request(cpu)
    np.savez_compressed(
        args.out, repo_id=args.repo_id, noise=noise[0].numpy(), prefix=prefix.cpu().numpy(),
        expected=plain[0].float().cpu().numpy(), expected_rtc=guided[0].float().cpu().numpy(),
        lerobot_ms=plain_ms, lerobot_rtc_ms=guided_ms,
        max_action_dim=config.max_action_dim, **request)
    peak = f', peak {torch.cuda.max_memory_allocated() / 2**20:.0f} MiB' if cuda else ''
    print(f'{args.out}: LeRobot {args.device} {plain_ms:.1f} ms, RTC {guided_ms:.1f} ms{peak}')
    return 0


def check(args: argparse.Namespace) -> int:
    client = VlaCppClient(args.server_url, args.timeout_s)
    with np.load(args.probe) as npz:
        probe = SimpleNamespace(**npz)
    inputs = {'images': list(probe.images), 'lang_tokens': probe.lang_tokens,
              'state': probe.state, 'noise': probe.noise}
    dims = probe.expected.shape[1]
    prefix = np.zeros((len(probe.prefix), int(probe.max_action_dim)), np.float32)
    prefix[:, :dims] = probe.prefix
    rtc = {'prev_chunk': prefix, 'inference_delay': RTC_DELAY, **RTC}
    worst = 0.0
    for name, guidance, expected, lerobot_ms in (
            ('plain', None, probe.expected, probe.lerobot_ms),
            ('RTC', rtc, probe.expected_rtc, probe.lerobot_rtc_ms)):
        chunk, ms = _timed(lambda: client.predict(**inputs, rtc=guidance), args.repeats, False)
        error = np.abs(chunk[:, :dims] - expected)
        worst = max(worst, float(np.median(error)))
        print(f'{name:5} error median {np.median(error):.4f}, mean {error.mean():.4f}, max '
              f'{error.max():.2f} (normalized units); '
              f'round trip {ms:.1f} ms, engine {client.last_latency_ms:.1f} ms, '
              f'LeRobot {float(lerobot_ms):.1f} ms')
    passed = worst <= args.tolerance
    print('PASS' if passed else f'FAIL: over the {args.tolerance} tolerance')
    return 0 if passed else 1


def main() -> int:
    parser = argparse.ArgumentParser(prog='vla_vlacpp', description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(required=True)
    p = commands.add_parser('export', help='LeRobot checkpoint -> identity-stats GGUF')
    p.add_argument('--repo-id', required=True, help='Hub repo or local pretrained_model folder')
    p.add_argument('--vlacpp-src', required=True, help='vla.cpp source tree (converters)')
    p.add_argument('--out', required=True)
    p.add_argument('--tmp-dir', default=None, help='where a merged LoRA checkpoint is staged')
    p.set_defaults(run=export)
    p = commands.add_parser('record', help='record the LeRobot reference')
    p.add_argument('--repo-id', required=True)
    p.add_argument('--device', default='cuda')
    p.add_argument('--task', default='pick up the object and place it in the bin')
    p.add_argument('--seed', type=int, default=0)
    p.add_argument('--repeats', type=int, default=10)
    p.add_argument('--out', required=True, help='probe .npz (model.vlacpp.probe_file)')
    p.set_defaults(run=record)
    p = commands.add_parser('check', help='compare a running vla-server with the reference')
    p.add_argument('--probe', required=True)
    p.add_argument('--server-url', default='tcp://127.0.0.1:5555')
    p.add_argument('--timeout-s', type=float, default=60.0)
    p.add_argument('--tolerance', type=float, default=0.015, help='median error, normalized units')
    p.add_argument('--repeats', type=int, default=10)
    p.set_defaults(run=check)
    args = parser.parse_args()
    apply_deploy_patches()
    return args.run(args)


if __name__ == '__main__':
    sys.exit(main())
