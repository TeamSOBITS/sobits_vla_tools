# Copyright 2026 AI Robot Association (AIRoA)
# SPDX-License-Identifier: Apache-2.0
#
# Derived from airoa-org/openarm-pipeline policy/airoa0_inference/serve_policy.py
# (Apache-2.0). Modified by Team SOBITS, 2026: runs on sobits_vla_deploy.airoa0.sampler,
# adds the pre-trained checkpoint (standard flow sampler, external norm stats), a
# per-request prompt, the optional stage head and a saved copy of the last request.
"""HTTP policy server for AIRoA-0 checkpoints (JAX, AIRoA-0 venv, no ROS).

    PYTHONPATH=<sobits_vla_tools>/sobits_vla_deploy python -m sobits_vla_deploy.airoa0.serve \
        --checkpoint ~/airoa0/weights/examples/orange_pyramid

POST /infer  .npz body -> JSON {"actions": [n][20], ...}; POST /reset; GET /metadata.
The protocol is AIRoA's (openarm-pipeline doc/policy.md) plus an optional `prompt` key.
"""

import argparse
import http.server
import io
import json
import logging
import pathlib
import time

import jax
import numpy as np

from .sampler import (Airoa0Sampler, HISTORY_INTERVAL_S, HistoryBuffer, load_model, Normalizer,
                      ObservationBuilder, pa_token_row)

VIEWS = ("left_wrist_0_rgb", "right_wrist_0_rgb")
ACTION_HZ = 20.0


class Server:
    """One checkpoint, its input transforms and the per-session state history."""

    def __init__(self, args):
        self.args = args
        overrides = {"action_horizon": args.horizon} if args.horizon else None
        model, self.config, self.meta = load_model(args.checkpoint, overrides=overrides)
        norm = args.norm_stats or self.meta["norm_stats_path"]
        if not norm:
            raise SystemExit("this checkpoint ships no norm_stats.json: pass --norm-stats")
        self.normalizer = Normalizer(norm)
        self.builder = ObservationBuilder(self.config, self.normalizer, args.prompt_format)
        self.sampler = Airoa0Sampler(model, self.config, self.meta,
                                     stage_ema_decay=args.stage_ema_decay)
        self.nuf = bool(self.config.flash_enabled)
        self.task = args.prompt or self.meta.get("task_instruction") or ""
        if not self.task:
            raise SystemExit("no task instruction in the checkpoint: pass --prompt")
        # PA (subtask) appended to the prompt: fixed text, a fixed stage or the stage head.
        self.pa_tokens = None
        if args.pa_text:
            self.pa_tokens = pa_token_row(self.config, pa_text=args.pa_text)
        self.slots = self.builder.slots if self.config.use_temporal_proprio_memory else 0
        self.sessions = {}
        self.requests = 0

    def history(self, session):
        if session not in self.sessions:
            self.sessions[session] = HistoryBuffer(self.slots, self.normalizer.state_dim)
        return self.sessions[session]

    def reset(self, session):
        self.sessions.pop(session, None)
        if self.sampler.stage is not None:
            self.sampler.stage.reset()

    def metadata(self):
        return {
            "checkpoint": self.meta["checkpoint_dir"], "variant": self.meta["variant"],
            "mode": "nuf_cold" if self.nuf else f"standard_{self.args.num_steps}",
            "task": self.task, "pa_text": self.args.pa_text, "stage": self.args.stage,
            "stage_head": self.args.stage_head, "prompt_format": self.builder.prompt_format,
            "norm_stats": str(self.args.norm_stats or self.meta["norm_stats_path"]),
            "state_dim": self.normalizer.state_dim, "action_dim": self.normalizer.action_dim,
            "chunk_steps": self.config.flash_chunk_size if self.nuf else self.config.action_horizon,
            "action_hz": ACTION_HZ, "history_slots": self.slots,
            "history_interval_s": HISTORY_INTERVAL_S,
        }

    def infer(self, request):
        session = str(request["session"]) if "session" in request else "default"
        now = float(request["timestamp"]) if "timestamp" in request else time.monotonic()
        if "reset" in request and bool(request["reset"]):
            self.reset(session)
        state = np.asarray(request["state"], np.float32)
        images = {view: request[view] for view in VIEWS if view in request}
        seed = int(request["seed"]) if "seed" in request else 0
        prompt = str(request["prompt"]) if "prompt" in request else self.task
        history = self.history(session)
        start = time.perf_counter()
        window = history.window(now) if self.slots else None
        obs = self.builder(images, state, prompt, window)
        kwargs = dict(pa_tokens=self.pa_tokens, use_stage_head=self.args.stage_head,
                      stage=None if (self.args.stage_head or self.pa_tokens is not None)
                      else self.args.stage)
        rng = jax.random.key(seed)
        if self.nuf:
            sample = self.sampler.sample_nuf_cold(rng, obs, **kwargs)
        else:
            sample = self.sampler.sample_standard(rng, obs, self.args.num_steps, **kwargs)
        actions = self.normalizer.unnormalize_actions(np.asarray(sample, np.float32)[0])
        latency = time.perf_counter() - start
        if not np.isfinite(actions).all():
            raise ValueError("non-finite actions")
        history.add(now, state)  # only after a successful inference
        self.requests += 1
        if self.args.dump_dir:
            self.dump(request, actions, prompt)
        reply = {
            "actions": actions.tolist(), "action_hz": ACTION_HZ, "latency_s": latency,
            "history_slots_used": int(window[1].sum()) if window is not None else 0,
        }
        if self.sampler.stage is not None and self.sampler.stage.ema is not None:
            reply["stage"] = int(np.argmax(self.sampler.stage.ema[0]))
        return reply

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
                logging.info("infer %d: %.3f s, history %d", server.requests,
                             reply["latency_s"], reply["history_slots_used"])
                self._reply(200, reply)
            except Exception as error:  # report, keep serving
                logging.exception("request failed")
                self._reply(400, {"error": f"{type(error).__name__}: {error}"})

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--checkpoint", required=True,
                        help="folder with params/ and model_config.json")
    parser.add_argument("--norm-stats", default=None,
                        help="norm_stats.json (or its folder); default: the checkpoint's own. "
                             "pretrained/ ships none")
    parser.add_argument("--prompt", default=None,
                        help="task instruction; default: the checkpoint's. A request's `prompt` "
                             "key overrides it")
    parser.add_argument("--prompt-format", default=None, choices=("pi05", "stage_pa"),
                        help="default: stage_pa for PA-conditioned checkpoints, else pi05")
    parser.add_argument("--pa-text", default=None, help="fixed PA (subtask) text")
    parser.add_argument("--stage", type=int, default=0,
                        help="checkpoint stage whose PA is used (default 0)")
    parser.add_argument("--stage-head", action="store_true",
                        help="pick the PA from the stage head (EMA over requests)")
    parser.add_argument("--stage-ema-decay", type=float, default=0.5)
    parser.add_argument("--num-steps", type=int, default=10,
                        help="flow steps of the standard sampler (non-NUF checkpoints)")
    parser.add_argument("--horizon", type=int, default=0,
                        help="action horizon override (pretrained default 32)")
    parser.add_argument("--dump-dir", default=None, help="save every request and reply here")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s")

    server = Server(args)
    logging.info("Compiling (first call)...")
    blank = np.zeros((480, 640, 3), np.uint8)
    dump, args.dump_dir = args.dump_dir, None
    server.infer({"state": np.zeros(server.normalizer.state_dim, np.float32),
                  "session": "warmup", **{view: blank for view in VIEWS}})
    server.reset("warmup")
    server.requests, args.dump_dir = 0, dump
    httpd = http.server.HTTPServer((args.host, args.port), make_handler(server))
    logging.info("Serving %s on http://%s:%d", server.metadata(), args.host, args.port)
    httpd.serve_forever()


if __name__ == "__main__":
    main()
