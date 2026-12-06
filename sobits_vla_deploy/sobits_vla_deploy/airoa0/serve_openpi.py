# Copyright 2026 AI Robot Association (AIRoA)
# SPDX-License-Identifier: Apache-2.0
#
# YubiInputs, YubiOutputs, the pi05_cup train config and adjust_contrast are ported from
# airoa-org/yubi-real2sim c1d5d41 (Apache-2.0): robosuite_env/policy/yubi_openpi/
# yubi_policy.py and config_yubi.py, robosuite_env/policy/policy_io.py. Their _parse_image is
# copied from openpi (https://github.com/Physical-Intelligence/openpi, commit e6b0441,
# src/openpi/policies/libero_policy.py), Copyright the openpi authors, Apache-2.0.
# Modified by Team SOBITS, 2026: inference-only config (no LeRobot repack), the HTTP protocol
# of serve.py, per-request prompt and seeded noise, optional wrist contrast. Numerics unchanged.
"""HTTP policy server for stock openpi pi0.5 YUBI checkpoints (JAX, upstream openpi, no ROS).

    OPENPI_DATA_HOME=~/airoa0/openpi_cache XLA_PYTHON_CLIENT_MEM_FRACTION=0.6 \
    PYTHONPATH=<sobits_vla_tools>/sobits_vla_deploy ~/airoa0/venv_openpi/bin/python \
        -m sobits_vla_deploy.airoa0.serve_openpi --checkpoint ~/airoa0/weights_r2s/pi05_cup

POST /infer  .npz body -> JSON {"actions": [32][16], ...}; POST /reset; GET /metadata.
Request: `state` (9,) = right hand_root in left hand_root [x,y,z,qx,qy,qz,qw] + 2 finger
angles; `left_wrist_0_rgb`, `right_wrist_0_rgb` HxWx3 uint8 RGB; optional `prompt`, `seed`.
Actions per step: [left d(xyz, qxyzw), right d(xyz, qxyzw), gripL, gripR], each pose delta
in that hand's own frame relative to the previous step; the client integrates them.
"""

import argparse
import dataclasses
import http.server
import io
import json
import logging
import pathlib
import time

import einops
import jax
import numpy as np
from openpi import transforms
from openpi.models import pi0_config
from openpi.policies import policy_config
from openpi.training import config as base_config

VIEWS = ("left_wrist_0_rgb", "right_wrist_0_rgb")
STATE_DIM = 9
ACTION_DIM = 16
ACTION_HZ = 10.0  # reference sim frame_hz; it executed 16 of the 32 steps per chunk
DEFAULT_PROMPT = "Pick up the cup with your right hand and set it on the plate."


def _parse_image(image) -> np.ndarray:
    image = np.asarray(image)
    if np.issubdtype(image.dtype, np.floating):
        image = (255 * image).astype(np.uint8)
    if image.ndim == 3 and image.shape[0] == 3:
        image = einops.rearrange(image, "c h w -> h w c")
    return image


def adjust_contrast(image, factor, midpoint=127.5):
    """Scale uint8 RGB contrast around mid-grey (the reference sim used 0.7 before resizing)."""
    arr = np.asarray(image)
    if factor == 1.0:
        return arr
    adjusted = (arr.astype(np.float32) - midpoint) * factor + midpoint
    return np.clip(np.rint(adjusted), 0.0, 255.0).astype(np.uint8)


@dataclasses.dataclass(frozen=True)
class YubiInputs(transforms.DataTransformFn):
    """State = left-to-right relative pose (7) + finger joints (2), padded to action_dim."""

    action_dim: int = 32

    def __call__(self, data: dict) -> dict:
        left_image = _parse_image(data["observation.image.left"])
        right_image = _parse_image(data["observation.image.right"])
        rel_pose = np.asarray(data["observation.pose.left_hand_root_to_right_hand_root.absolute"],
                              dtype=np.float32)
        joints = np.asarray(data["observation.joint_states"], dtype=np.float32)
        state = transforms.pad_to_dim(np.concatenate([rel_pose, joints], axis=-1),
                                      self.action_dim)
        inputs = {
            "state": state,
            "image": {
                "base_0_rgb": np.zeros_like(left_image),
                "left_wrist_0_rgb": left_image,
                "right_wrist_0_rgb": right_image,
            },
            "image_mask": {
                "base_0_rgb": np.False_,
                "left_wrist_0_rgb": np.True_,
                "right_wrist_0_rgb": np.True_,
            },
        }
        if "prompt" in data:
            inputs["prompt"] = data["prompt"]
        return inputs


@dataclasses.dataclass(frozen=True)
class YubiOutputs(transforms.DataTransformFn):
    """Flat [left_relative(7), right_relative(7), finger(2)] per step."""

    def __call__(self, data: dict) -> dict:
        return {"actions": np.asarray(data["actions"])[:, :ACTION_DIM]}


@dataclasses.dataclass(frozen=True)
class YubiInferenceDataConfig(base_config.DataConfigFactory):
    """The reference LeRobotYubiDataConfig minus its training-only LeRobot repack."""

    def create(self, assets_dirs, model_config) -> base_config.DataConfig:
        return dataclasses.replace(
            self.create_base_config(assets_dirs, model_config),
            data_transforms=transforms.Group(inputs=[YubiInputs()], outputs=[YubiOutputs()]),
            model_transforms=base_config.ModelTransformFactory()(model_config),
        )


def yubi_train_config(checkpoint, horizon):
    """Reference `pi05_cup`-style config; the asset id is the checkpoint's assets/<name>/."""
    assets = sorted(p for p in (checkpoint / "assets").iterdir()
                    if (p / "norm_stats.json").is_file())
    if len(assets) != 1:
        raise SystemExit(f"need exactly one assets/<name>/norm_stats.json in {checkpoint}")
    name = assets[0].name
    return base_config.TrainConfig(
        name=name,
        model=pi0_config.Pi0Config(pi05=True, action_dim=32, action_horizon=horizon),
        data=YubiInferenceDataConfig(
            repo_id=name,
            assets=base_config.AssetsConfig(assets_dir=str(checkpoint / "assets"), asset_id=name),
            base_config=base_config.DataConfig(prompt_from_task=True),
        ),
    ), assets[0] / "norm_stats.json"


class Server:
    """One openpi Policy (openpi's own normalization, tokenizer and flow sampler)."""

    def __init__(self, args):
        self.args = args
        checkpoint = pathlib.Path(args.checkpoint).expanduser().resolve()
        self.train_config, self.norm_stats = yubi_train_config(checkpoint, args.horizon)
        self.checkpoint = checkpoint
        self.policy = policy_config.create_trained_policy(
            self.train_config, checkpoint, sample_kwargs={"num_steps": args.num_steps})
        self.task = args.prompt
        self.requests = 0

    def reset(self, session):
        pass  # the policy keeps no state between requests

    def metadata(self):
        return {
            "checkpoint": str(self.checkpoint), "config": self.train_config.name,
            "mode": "openpi_pi05", "task": self.task, "num_steps": self.args.num_steps,
            "norm_stats": str(self.norm_stats), "wrist_contrast": self.args.wrist_contrast,
            "state_dim": STATE_DIM, "action_dim": ACTION_DIM,
            "chunk_steps": self.args.horizon, "action_hz": ACTION_HZ,
        }

    def noise(self, seed):
        shape = (self.args.horizon, self.train_config.model.action_dim)
        return np.asarray(jax.random.normal(jax.random.key(seed), shape), np.float32)

    def infer(self, request):
        state = np.asarray(request["state"], np.float32).reshape(-1)
        if state.shape != (STATE_DIM,):
            raise ValueError(f"state must have {STATE_DIM} values, got {state.shape}")
        if state[6] < 0.0:
            logging.warning("state qw < 0: the training state has qw > 0 (flip the quaternion)")
        images = [adjust_contrast(request[view], self.args.wrist_contrast) for view in VIEWS]
        seed = int(request["seed"]) if "seed" in request else 0
        prompt = str(request["prompt"]) if "prompt" in request else self.task
        obs = {
            "observation.image.left": images[0],
            "observation.image.right": images[1],
            "observation.pose.left_hand_root_to_right_hand_root.absolute": state[:7],
            "observation.joint_states": state[7:],
            "prompt": prompt,
        }
        start = time.perf_counter()
        actions = np.asarray(self.policy.infer(obs, noise=self.noise(seed))["actions"],
                             np.float32)
        latency = time.perf_counter() - start
        if not np.isfinite(actions).all():
            raise ValueError("non-finite actions")
        self.requests += 1
        if self.args.dump_dir:
            self.dump(request, actions, prompt)
        return {"actions": actions.tolist(), "action_hz": ACTION_HZ, "latency_s": latency}

    def dump(self, request, actions, prompt):
        """Keep each request's inputs and reply for offline inspection (--dump-dir)."""
        out = pathlib.Path(self.args.dump_dir).expanduser()
        out.mkdir(parents=True, exist_ok=True)
        arrays = {key: request[key] for key in request.files}
        np.savez_compressed(out / f"request_{self.requests:06d}.npz", actions=actions,
                            prompt_used=prompt, **arrays)


def make_handler(server):
    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, *args):  # one line per request is logged in do_POST
            pass

        def _reply(self, code, payload):
            body = json.dumps(payload).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _body(self):
            return self.rfile.read(int(self.headers.get("Content-Length", 0)))

        def do_GET(self):
            if self.path == "/metadata":
                return self._reply(200, server.metadata())
            self._reply(404, {"error": "unknown path"})

        def do_POST(self):
            try:
                if self.path == "/reset":
                    server.reset(self._body().decode() or "default")
                    return self._reply(200, {"ok": True})
                if self.path != "/infer":
                    return self._reply(404, {"error": "unknown path"})
                reply = server.infer(np.load(io.BytesIO(self._body()), allow_pickle=False))
                logging.info("infer %d: %.3f s", server.requests, reply["latency_s"])
                self._reply(200, reply)
            except Exception as error:  # report, keep serving
                logging.exception("request failed")
                self._reply(400, {"error": f"{type(error).__name__}: {error}"})

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--checkpoint", required=True,
                        help="folder with params/ and assets/<name>/norm_stats.json")
    parser.add_argument("--prompt", default=DEFAULT_PROMPT,
                        help="task instruction (default: the reference pi05_cup profile's). "
                             "A request's `prompt` key overrides it")
    parser.add_argument("--horizon", type=int, default=32, help="action horizon (trained 32)")
    parser.add_argument("--num-steps", type=int, default=10, help="flow-matching Euler steps")
    parser.add_argument("--wrist-contrast", type=float, default=1.0,
                        help="contrast factor applied before resizing (reference sim: 0.7)")
    parser.add_argument("--dump-dir", default=None, help="save every request and reply here")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s", force=True)

    server = Server(args)
    logging.info("Compiling (first call)...")
    blank = np.zeros((480, 640, 3), np.uint8)
    dump, args.dump_dir = args.dump_dir, None
    server.infer({"state": np.zeros(STATE_DIM, np.float32), **{view: blank for view in VIEWS}})
    server.requests, args.dump_dir = 0, dump
    httpd = http.server.HTTPServer((args.host, args.port), make_handler(server))
    logging.info("Serving %s on http://%s:%d", server.metadata(), args.host, args.port)
    httpd.serve_forever()


if __name__ == "__main__":
    main()
