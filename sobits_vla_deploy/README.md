# sobits_vla_deploy

## Purpose

Runs a trained VLA policy on the robot: the fourth and fifth pipeline
stages (rosbag → dataset → training → **deploy** → **eval**). The deploy
node loads a LeRobot checkpoint, builds observations from live robot
topics, runs inference, and executes actions on the real/sim robot; the
`eval/` subpackage separately analyzes the episode logs it writes.

## Nodes / executables

| Executable | Class / module | Role |
|---|---|---|
| `sobits_vla_deploy` | `deploy_node.py`, class `LeRobotDeployNode` (node name `sobits_vla_deploy`) | Loads the policy, runs the control loop, exposes PLAY/STOP/RESET. |
| `vla_experiment_runner` | `experiment_runner.py` (node name `vla_experiment_runner`) | Drives N episodes unattended against a running deploy node. |
| `vla_eval` | `eval/cli.py:main` | Offline analysis of episode logs — tables + figures, no ROS. |
| `vla_vlacpp` | `vlacpp_tools.py:main` | `export` / `record` / `check` a checkpoint for the vla.cpp backend, no ROS. |

`deploy_node.py` is a thin wrapper; runtime collaborators are
`policy_loader.py`, `obs_builder.py`, `inference_engine.py`,
`action_chunk_buffer.py`, `action_interpolator.py`, `action_executor.py`, and
`episode_logger.py` (facade over the `episode_logging/` subpackage:
`scene_probe.py`, `step_log.py`, `termination.py`). `sobits_vla_deploy.py`
and `vla_episode_logger.py` are deprecated import shims — new code should
import `deploy_node` / `episode_logger` directly.

## Parameters

Schema-driven (`_SCHEMA` in `deploy_node.py`; see
`sobits_vla_deploy/sobits_vla_deploy/deploy_node.py:95`):

| Group | Covers |
|---|---|
| `model.*` | `repo_id`, `policy_class`, `device`, `use_amp`, `use_relative_actions`, `fake_policy` (hold-pose stand-in, no lerobot/torch; see "Dry run"), `action_space` (`joint` or `ee`), `ee_rotation` (`rotvec` or `rpy`, must match the checkpoint's `ee.*` names), `vlacpp.*` (`enabled`, `server_url`, `timeout_s`, `probe_file`, `probe_tol`; see "vla.cpp backend"). |
| `ee_servo.*` | `max_lin_step_m`, `max_ang_step_rad` -- per-step clamp on EE servo targets in `action_space: ee` mode. |
| `runtime.*` | `control_hz`, `actions_per_chunk`, `async_enabled`, `action_interpolation_multiplier`. |
| `rtc.*` | Real-Time Chunking guidance knobs. |
| `status.*` | `rate_hz` (default `1.0`) -- heartbeat rate of `~/status`. |
| `gamepad.*` | `command_service` (this node advertises `~/command`), `controller`, per-controller `button_mapping`, deadman safety trigger. |
| `logging.*` | Episode-log directory + scene-config YAML for termination baselines. |
| `task.*` | Pick/place success thresholds, timeout, tilt/fall detection. |
| `reset.*` | `world_service` (consumer form: `world_reset_node/reset_simulation`, `simulation_interfaces/srv/ResetSimulation` of sobits_sim_worlds' `world_reset_node.py`, called with `SCOPE_STATE`; the task is the reset node's `world_reset.task`), `timeout_s`, `world_reset_scene` (read by the launch when `world_reset_scene:=` is not given; empty = `world_reset_<robot_name>`). |

`robot.*` (joints/topics/cameras) comes from the shared robot descriptor,
not this schema — see `sobits_vla_common`.

`robot.grip_remap.*` runs a model trained on one hand with another (e.g. the
floating-YUBI shelf model of `deploy_config_yubi_floating` on the floating
EN02-OP rig, as a layered config, see "Configs"): `groups`
(this robot's hand groups), `features` (the model's gripper feature per group),
`model_close` / `model_open` (that feature's close and open values). The model
value is read as a fraction between them and the group's descriptor `close` /
`open` states get the same fraction; the measured hand maps back (mean over
the joints that differ between the states) for the state input. Relative-mode
exclusion follows the group (`grip_remap.py`).

## Topics / services

Owner-private naming: node name `sobits_vla_deploy`.

| Advertises | Consumes |
|---|---|
| `~/play` (Bool), `~/task` (String) | Robot I/O (joint states, cameras, cmd_vel — absolute) |
| `~/update_task` (`VlaUpdateTask`), `~/command` (`VlaCommand`) | `world_reset_node/reset_simulation` (`ResetSimulation`, consumer form) |
| `~/episode_done` (String) | — |
| `~/status` (`sobits_interfaces/VlaStatus`, reliable + transient-local, depth 1) | — |
| `~/action_chunk` (String, JSON: every merged chunk stamped at its observation and merge, the model's input state, EE frames and input cameras; read by `sobits_vla_visualization`, sent only while subscribed) | — |
| `~/action_sent` (String, JSON: per control tick, the clamped command sent and the measured joints; sent only while subscribed) | — |

`vla_experiment_runner` is a consumer: `command_service` defaults to
`sobits_vla_deploy/command`, `episode_done_topic` to
`sobits_vla_deploy/episode_done`.

## Status feed

`~/status` publishes `VlaStatus` with `stage = STAGE_DEPLOY`: a heartbeat at
`status.rate_hz` (steady clock, so a paused sim does not stall it) plus one
message immediately on every event. Fields: `state` (`STOPPED`, `PLAYING`,
`RESETTING`, `ERROR`), `event` and `event_seq`, `task_name`, `episode_name`
(`episode_<n>` of this process), `elapsed_sec` (the node's episode clock; with
a deadman it starts at the first engagement and freezes at stop), `policy`,
`deadman_enabled` / `deadman_engaged`, `steps`, `inference_hz` (rolling window
of chunk inferences, 0 when idle) and `outcome`.

| Trigger | State | Event |
|---|---|---|
| PLAY | `PLAYING` | `STARTED` |
| deadman pressed / released | `PLAYING` | `ENGAGED` / `RELEASED` |
| STOP while playing, or auto-termination | `RESETTING` | `STOPPED` (outcome set) |
| world reset finished after an episode | `STOPPED` | `EPISODE_DONE` (outcome set; mirrors `~/episode_done`) |
| idle STOP / RESET | `RESETTING`, then `STOPPED` | none, then `RESET_DONE` |
| task set (`~/task`, `~/update_task`) | unchanged | `TASK_SET` |
| unsupported command | unchanged | `REJECTED` |

The deadman latch is cleared on every PLAY and STOP, so a trigger still held
across STOP -> PLAY engages again instead of leaving the robot frozen.

## Dry run (`model.fake_policy`)

`model.fake_policy: true` swaps the checkpoint for a stand-in that holds the
measured pose (zero for `*.vel` keys), so PLAY/STOP/RESET, the deadman and the
status feed can run in the sim without lerobot, torch or pixi:

```
ros2 launch sobits_vla_deploy sobits_vla_deploy.launch.py deploy_config:=<fake.yaml> fake_policy:=true use_sim_time:=true robot_name:=sobit_home
```

The `fake_policy` launch arg runs the node on the system python
(`PYTHONNOUSERSITE=1`, no pixi prefix). `<fake.yaml>` is a layered config (see
"Configs") with `model.fake_policy: true`; excluding the right arm and the hand
cameras leaves only `head_camera` to stream.

## vla.cpp backend (`model.vlacpp`)

`model.vlacpp.enabled: true` runs the configured LeRobot checkpoint's forward in
[vla.cpp](https://github.com/VinRobotics/vla.cpp)'s `vla-server` (C++/ggml) instead of PyTorch. LeRobot
stays the default; the same deploy config serves both.

Measured on an RTX 3080 Ti with RTC, median per chunk, without and with Gazebo running:

| Model | LeRobot | vla.cpp | LeRobot, Gazebo | vla.cpp, Gazebo | GPU memory, LeRobot / `vla-server` |
|---|---|---|---|---|---|
| SmolVLA | 149 ms | 57 ms | 180 ms | 74 ms | 1.7 / 1.7 GB |
| pi0 | 160 ms | 90 ms | 213 ms | 107 ms | 9.2 / 5.7 GB |
| pi0.5 | 193 ms | 95 ms | 232 ms | 108 ms | 9.7 / 5.7 GB |

The LeRobot times are the forward only; the vla.cpp times include pre- and postprocessing. 85 to 91 ms of the
pi0 / pi0.5 time is the network itself, so the Python side costs about 4 ms per chunk (SmolVLA 12 ms). In
the running deploy node LeRobot is slower than this benchmark: about 310 to 375 ms per chunk in Gazebo.
The deploy node adds 80 to 210 MiB on top of `vla-server`.

Actions on real dataset frames match LeRobot about as closely as LeRobot matches itself under +-1 level pixel
noise. The real robot is untested.

Task success in Gazebo (tomato can into the bin, 10-episode blocks alternating between the backends):

| Checkpoint | LeRobot | vla.cpp |
|---|---|---|
| SmolVLA | 48/60 | 49/60 |
| pi0 | 17/20 | 19/20 |
| pi0.5 | 19/20 | 18/20 |
| pi0, relative actions | 19/20 | 19/20 |
| pi0.5, relative actions | 18/20 | 17/20 |
| All | 121/140 | 122/140 |

No difference was found. The 95 % interval of the difference is -7 to +9 points over all episodes, but about
+-15 points for SmolVLA and +-20 for each other checkpoint, so a smaller difference per model is not excluded.

### Setup

```
sudo apt install libzmq5
scripts/install_vlacpp.sh            # from the repo root; `cpu` for a host without an NVIDIA GPU
```

It installs the pinned release into `~/vla.cpp` and prints the server command (`~/vla.cpp/vla-server`) and the
converter path. The CUDA build needs driver >= 580. `pyzmq`, `protobuf` and `gguf` come with the pixi env: run
`pixi install -e gpu` after updating an older checkout, and rebuild the package for the `vla_vlacpp` command.

### Run

Run `vla_vlacpp` in the pixi `gpu` env, once per checkpoint:

```
R=<hf_user>/<checkpoint>             # or a local pretrained_model folder
vla_vlacpp export --repo-id $R --vlacpp-src ~/vla.cpp/src-v1.0.0 --out ~/vla.cpp/model.gguf
vla_vlacpp record --repo-id $R --out ~/vla.cpp/model.npz       # LeRobot's reference, latency, peak VRAM
```

Then deploy. `vlacpp_gguf` starts the server with the node, which waits until the model is loaded; when the
server exits, the launch ends:

```
ros2 launch sobits_vla_deploy vla_experiment.launch.py deploy_config:=<config> \
  vlacpp_gguf:=~/vla.cpp/model.gguf vlacpp_probe:=~/vla.cpp/model.npz
```

For a server started by hand (another PC, or to keep it loaded between launches), give `vlacpp_server`
instead of `vlacpp_gguf`:

```
~/vla.cpp/vla-server ~/vla.cpp/model.gguf --bind tcp://127.0.0.1:5555
vla_vlacpp check --probe ~/vla.cpp/model.npz                   # error + latency; exit 1 when it differs
ros2 launch ... vlacpp_server:=tcp://127.0.0.1:5555 vlacpp_probe:=~/vla.cpp/model.npz
```

The `vlacpp_*` arguments override the config (both launch files), so an A/B run changes only the launch line.
The server log must say `backend = CUDA`: without a usable GPU it runs on the CPU, at seconds
per chunk.

### Rules

- Served: `smolvla`, `pi0`, `pi05`. Anything else is refused. LoRA adapters are merged at export.
- Only the network forward moves. The checkpoint's own processors still tokenize, normalize and compose
  relative / EE-relative actions, on the CPU; LeRobot's own method resizes the images. RTC runs in the server.
- So the GGUF **must** come from `vla_vlacpp export`, which bakes identity stats. A GGUF made with vla.cpp's
  converters alone normalizes twice.
- The protocol carries no model name. Set `probe_file`: at start the node replays the recorded LeRobot
  prediction and refuses a server whose median action error exceeds `probe_tol` (0.015, normalized units).
  Measured: right model up to 0.007, wrong checkpoint from 0.087. The mean is no use: one grey level of image
  noise makes a finger close a step earlier in LeRobot too. Empty only logs a warning.
- `vla-server` has no authentication: bind it to `127.0.0.1`, not its default `*`.
- `SOBITS_PIN_PAD_DIMS=1` (pi0/pi05) has no effect on this backend.

## Dream-1 backend (`model.dream`)

`model.dream.enabled: true` runs [Dream Labs](https://platform.dreamlabs.ai/api-documentation/control-loop/)'
Dream-1 through `dream.DreamClient` instead of a lerobot checkpoint, as the
dreamlabs-docs pages "Your own control loop" / "On another arm" describe.
`dream_policy.py` sits behind the same seam as the fake policy (`predict_fn`):

- A `model.dream.tick_hz` timer hands the client every camera tick
  (`DreamPolicy.observe`: 16:9 center crop, 320x176 JPEG, RGB->BGR); the
  client keeps the last 9 frames 0.2 s apart itself.
- `InferenceEngine` calls `DreamPolicy.predict` when the chunk buffer runs
  low; it calls `get_action()` and maps `q_r_chunk` (joints, then grip) onto
  the `arm_group` / `hand_group` features. Every other active feature holds
  its measured value (`*.vel` -> 0), like the fake policy.
- `model.dream.ik` picks the route of the docs' "Two ways to run your arm":
  - `client` (route A): the client's IK
    solves the model's hand poses to joints from `arm_file`. One arm only, run
    as the model's **right** arm (`arm_group`, default `arm_left`); the model's
    left is reported parked (`parked_joints`, grip 1, black `video.wrist_l`).
    Name only the right arm in the prompt. SOBIT's right arm is a mirror of the
    left, and one arm file is one chain on both sides, so this route cannot
    drive both.
  - `own` (route B, `dream_pose.py`):
    no `ik`, `robot: other_embodiment`. The node sends each hand's TCP pose
    (the `ee.<name>.*` TF state, moved into the arm's `base_frame` and to the
    TCP by `tcp_xyz/approach/jaw`) and grip, six zeros as the joints, and
    reads `per_key`'s `action.<side>_eef_xyz/rot6/grip` back into `ee.<name>.*`
    targets for the sobits_teleop servo bridge (`model.action_space: ee`,
    `enable_servo_backend:=true`) and hand joints. Both arms, each as its own
    chain; a side with `ee: ''` is parked at `parked_pose`.
- The grip is 0 closed .. 1 open, projected onto / interpolated between
  `hand_closed` and `hand_open` (sobits_teleop quest.yaml open/close poses).
- The prompt is the task label; a new label or STOP starts a new Dream episode
  (`reset_episode()`), the client's seam smoothing is kept (`aggregate_fn_name:
  newest`), retryable refusals (`pool_warming`, `rate_limited`, timeouts) hold
  the arm and ask again, a key/billing/observation error stops inference.

**Before it moves anything, the tool center point is yours to measure.**
`model.dream.arm_file` is the JSON arm file (`urdf`, `base`, `flange`, `tcp`,
`approach`, `jaw`, `rest`) the client solves the model's hand poses with.
For the left arm it chains `arm_left_base_link` -> `arm_left_wrist_roll_link`
(7 joints); `tcp`, `approach` and `jaw` must be measured: the node refuses the
file until they are set. Run `dreamcli tcp` (in `~/dream-env`), give it the
SOBIT HOME URDF with its meshes, mark where the fingertips close, and point
`arm_file` at the file it writes. A link in the
URDF is not the tool center point. On route B the same three vectors go per
side under `model.dream.<side>.tcp_*`, in the descriptor's `ee_link` frame
(`hand_<side>_end_effector_link`); the node refuses to start while they are
missing.

The node needs the dream library, which lives in its own venv, not pixi:

```
ros2 launch sobits_vla_deploy sobits_vla_deploy.launch.py \
  deploy_config:=<dream.yaml> dream_env:=~/dream-env robot_name:=sobit_home
```

`dream_env` runs the node on that venv's interpreter (rclpy comes from the ROS
`PYTHONPATH`); `~/.dreamlabs/credentials` supplies the key. The config plays
rows at 20 Hz (`control_hz`), 48 per chunk, refilling with 18 left, and clamps
each row to 0.025 rad per arm joint / 0.08 rad per finger joint via
`robot_overrides` (the docs' 0.5 rad/s ramp and 0.05-a-row gripper limit).
Keep a hand on the e-stop: nothing else limits the model's targets.
`test/test_dream_policy.py` covers the backend with a stand-in client.

## AIRoA-0 backend (`model.airoa0`)

`model.airoa0.enabled: true` runs [AIRoA-0](https://github.com/airoa-org/AIRoA-0) (A-0) behind an HTTP
policy server instead of a lerobot checkpoint. The model is JAX on Python 3.11, so it lives in its own
venv; the node stays on pixi and only packs requests (`airoa0_policy.py`, protocol of AIRoA's
`airoa-org/openarm-pipeline` `doc/policy.md` plus an optional `prompt` key).

- State (11): right gripper tip in the left tip's frame (xyz, 6D rotation = first two matrix columns),
  then both finger openings [rad]. Rows (20): each tip's target relative to its pose at the
  observation, then both openings. The tip is 0.088 m along `<side>_hand_root` x, i.e.
  `tcp_offset_m: [0.033, 0, 0]` from `hand_*_end_effector_link`.
- Needs both YUBI grippers, both wrist cameras and both arms on the servo bridge:
  `model.action_space: ee`, `robot.descriptor_args: [hand_left_type=yubi, hand_right_type=yubi]`,
  `robot.exclude.groups: [arm_left, arm_right]`. The model has no base, lift or head action.
- One request per chunk, rows played at 20 Hz, then the next request (`async_enabled: false`); a chunk
  is anchored on the last commanded tip while the arm tracks it. Rows over AIRoA's step limits
  (40 mm / 10 deg first row, 100 mm / 30 deg between rows) cut the chunk.
- `model.airoa0.layout: yubi16` talks to `airoa0/serve_openpi.py` instead: AIRoA's plain pi0.5 YUBI
  policies (`airoa-org/yubi-real2sim`), state (9) = right hand in the left hand's frame (xyz,
  quaternion) and both openings, rows (16) = each hand's step from its previous row in its own frame,
  then both openings.
- The server (`sobits_vla_deploy/airoa0/`, see its README) is the release's missing sampler: identical
  to AIRoA's reference for post-trained checkpoints, plus a standard flow sampler for `pretrained/`
  (which ships no norm stats: pass `--norm-stats`).

```
# container, AIRoA-0 venv (pip install -e '.[train,test]' of AIRoA-0 at ab9c7ec); 7.2 GB of GPU memory
XLA_PYTHON_CLIENT_MEM_FRACTION=0.63 PYTHONPATH=<sobits_vla_tools>/sobits_vla_deploy \
  ~/airoa0/venv/bin/python -m sobits_vla_deploy.airoa0.serve --checkpoint <folder with params/>
# scored episodes (poses from whichever simulator runs: sobits_sim_worlds ScenePoses)
ros2 launch sobits_vla_deploy vla_experiment.launch.py \
  deploy_config:=<airoa0.yaml> enable_servo_backend:=true \
  world_reset_scene:=<world_reset.yaml> num_episodes:=100
```

`test/test_airoa0_policy.py` covers the client with a stand-in server.

## Outputs

Episode logs land under `<pkg_src>/logs/<model_label>/` by default,
resolved via `output_root('sobits_vla_deploy', 'logs')`; `eval/cli.py`'s
`--out` defaults to that same logs root's `eval/` subdirectory when omitted.
`logs/` carries the uniform `*\n!.gitignore\n` ignore.

## How to run

```
ros2 launch sobits_vla_deploy sobits_vla_deploy.launch.py deploy_config:=deploy_config_sobit_home robot_name:=sobit_home
ros2 launch sobits_vla_deploy vla_experiment.launch.py deploy_config:=<experiment>/deploy_config_x.yaml num_episodes:=20
```

### Configs

`config/` holds one default per robot: `deploy_config.yaml` (template), `deploy_config_sobit_home.yaml`
(tomato can -> kitchen bin, with sobits_vla_common's `world_reset_sobit_home`) and
`deploy_config_yubi_floating.yaml` (shelf -> bin SmolVLA from the Hub, `world_reset_yubi_floating`).
Experiment configs live with the experiment and name a default plus only what differs:

```yaml
extends: deploy_config_sobit_home          # a package stem, or a path relative to this file
/**:
  ros__parameters:
    model: {repo_id: "<hf_user>/<checkpoint>", policy_class: "...SmolVLAPolicy"}
    robot: {exclude: {groups: [arm_right, hand_right]}}
    task: {common: {tracked_model_name: pear}}
    reset: {world_reset_scene: world_reset_pear.yaml}   # beside this file
```

Mappings merge key by key, lists and scalars replace, `__unset__` drops a default key; relative file
names (servo params, world_reset, arm files) resolve beside the file that names them. The launch writes
the merged file to `~/.cache/sobits_vla/configs/` (`sobits_vla_common.layered_config`). The same works
for `world_reset_scene:=`, conversion `config_file:=`, collection `collection_config:=` and training
`config_file:=`.

Verified args (`--show-args`, both files): `enable_gpu` (default `true`,
runs under the `gpu` pixi env — needed for torch/lerobot), `pixi_env`,
`pixi_manifest`, `robot_name`, `enable_world_reset`, plus per-file overrides
(`deploy_config`/`config_file`, `controller`, `model_*`, `fake_policy`,
`dream_env` for the first; `model_label`, `log_dir`, `num_episodes`,
`episode_timeout_s`, `done_wait_margin_s`, `lift_success_m`, `fall_z_drop_m`
for the second; `world_reset_scene`, `enable_servo_backend`, `use_sim_time`,
`vlacpp_gguf`, `vlacpp_server`, `vlacpp_probe`, `vlacpp_bin` for both).

### EE action mode (`model.action_space: ee`)

`enable_servo_backend:=true` brings up `sobits_teleop`'s
`arm_backend_servo.launch.py` (MoveIt Servo + `servo_target_bridge`) so the
deploy node can stream `ee.{arm}.*` actions as TF targets instead of joint
commands. `/<robot_name>/move_group` must already be running — the include
fetches robot description/kinematics params from it and waits up to 60 s
before aborting. If the deploy node dies or stops publishing, the bridge
holds the last commanded TF target until servo's `incoming_command_timeout`
(0.5 s) pauses motion — it does not freeze instantly. The bridge also clamps
commanded targets to a 1.10 m reach from its configured origin frame.

Floating rigs (`<hand>_floating`, ee entries with `pose_action: true` in robot_overrides) need no
servo: the same clamped targets go out as hand-root poses (`PoseStamped` in the EE reference frame) on
`ee_servo.pose_target_topic` (default `hand_{side}/pose_target`, the simulator's pose drive, as the
teleop sends them); root -> TCP is read from TF. A robot mixes no pose_action and servo arms. Example:
`deploy_config_yubi_floating` with `world_reset_yubi_floating` (world_reset
`reset_pose` groups with `pose_topic` move the hands back to rest).

`model.ee_rotation` (`rotvec`, default, or `rpy`) must match the checkpoint's
`ee.*` feature names; the loader refuses a mismatch, and `quat` checkpoints
are not deployable (ObsBuilder and the servo publisher handle rotvec and rpy
only).

#### Relative EE actions

Datasets store absolute EE poses. A checkpoint trained with
`robot.ee_relative_actions: true` (sobits_vla_training) carries the sobits
`sobits_ee_relative_actions` / `sobits_ee_absolute_actions` processor pair,
so each predicted step is a pose relative to the observation pose
(UMI-style, `A_k = inv(T_obs) · T_k`) and `postprocessor()` composes it back
as `T_obs · A_k` on the observation the preprocessor cached. Nothing needs
to be set in the deploy config; the loader re-pairs the steps and refuses:

- LeRobot's per-component `use_relative_actions` on `ee.*` names that are
  not in `relative_exclude_joints` (a rotation cannot be subtracted per
  component);
- an EE relative step without a preprocessor, or an unpaired step;
- `rtc.enabled` with any relative model — the RTC prefix from the previous
  chunk is anchored on the previous observation and is not re-anchored yet.

### Limitations

Composed targets are absolute in the descriptor's EE `reference_frame`
(`body_lift_link` on sobit_home); if the base drives during a chunk they go
stale (same as absolute mode). `ee_servo.max_lag_m` / `max_lag_rad` bound how
far a target may lead the measured pose, so a stalled arm does not bank a
chunk's worth of steps; non-finite targets are dropped. RTC is unavailable with
relative models until the prefix is re-anchored.

## How to test

```
cd ~/colcon_ws
source /opt/ros/jazzy/setup.bash && source install/setup.bash
colcon test --packages-select sobits_vla_deploy --test-result-base build/sobits_vla_deploy
colcon test-result --test-result-base build/sobits_vla_deploy

cd src/sobits_vla_tools
pixi run -e gpu python -m pytest sobits_vla_deploy/test/ -q --ignore-glob='*test_flake8.py' --ignore-glob='*test_pep257.py' --ignore-glob='*test_copyright.py'
```

Without torch/pandas (the colcon container) `conftest.py` skips the modules
that need them; the pixi run covers those. `test_deploy_status.py`,
`test_deadman.py` and `test_fake_policy.py` are pure; `test_deploy_status_wire.py`
checks the `VlaStatus` constants and `to_msg` mapping against the built message.

`test_vla_deploy_unit.py` covers `ActionChunkBuffer`, `ActionInterpolator`,
episode-logger termination logic; `test_eval_metrics.py` /
`test_eval_resample_context.py` cover `eval/metrics.py` against synthetic
episode logs with hand-computed expected values.

`test_vlacpp_policy.py` covers the vla.cpp client, RTC request, probe and
export stats against a stand-in server.
