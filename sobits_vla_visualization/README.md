# sobits_vla_visualization

## Purpose

Inference visualizer for the deploy stage: shows what the policy *predicted* next to what the robot
*did*, in a [Rerun](https://rerun.io) web viewer. Per episode you can scrub through:

- **3D scene** (view frame = `fixed_frame`, default `base_footprint`):
  - robot model from `robot_description`, posed by live TF;
  - **latest predicted chunk** per EE: a path plus one point per row, coloured by the predicted
    gripper (red = closed end of the joint range, green = open end); TCP axes at the first,
    middle and last rows;
  - the previous chunks as faint lines;
  - the **commanded** TCP trail (blue): `pose_target` shifted from hand root to TCP;
  - the **measured** TCP trail (white), from TF.
- **Camera panels**: the model's input cameras, taken from the chunk feed, plus any
  `extra_cameras` (e.g. a third-person view).
- **Plots**:
  - tracking error: chunk row due − measured, and commanded − measured;
  - gripper: predicted vs measured;
  - TCP x/y/z: predicted (dashed) vs measured.
- **Event log**: episode start, and stop with its outcome.

Everything is stamped with sim time. Each episode, as reported by deploy `~/status`, gets its own
recording. Recordings are served live and, with `save_dir` set, also written as
`<save_dir>/<episode>_<task>.rrd`.

Why Rerun and not a fork of `lerobot-dataset-visualizer`: that viewer is a Next.js app that reads
recorded LeRobot datasets and poses USD robot models from the Hub. It has no notion of predicted
chunks or live ROS data. Rerun provides the timeline, the TF-frame graph, the URDF loader, images,
plots, the web viewer and file recording; this package only maps ROS and deploy data onto it.

## Nodes / executables

`inference_viz` (`inference_viz_node.py`, node `sobits_vla_inference_viz`):
- `chunk_track.py`: pure chunk parsing and timing, no ROS or Rerun.
- `rerun_scene.py`: layout and logging.

## Parameters

| name | default | meaning |
|---|---|---|
| `robot` | `yubi_floating` | robot namespace |
| `deploy_node` | `sobits_vla_deploy` | deploy node name (feeds `~/action_chunk`, `~/status`) |
| `fixed_frame` | `base_footprint` | 3D view and trail frame |
| `extra_cameras` | `['']` | extra image topics (raw or `.../compressed`) |
| `pose_target_topic` | `/{robot}/hand_{side}/pose_target` | commanded hand-root pose; `''` skips it |
| `trail_s` | `8.0` | trail length [s] |
| `history_chunks` | `4` | previous chunks kept per EE |
| `image_hz` / `tick_hz` | `10` / `20` | camera and measured-TCP logging rates |
| `save_dir` | `''` | write one `.rrd` per episode |
| `bind_ip` / `web_port` / `grpc_port` | `127.0.0.1` / `9090` / `9876` | viewer endpoints |

## Topics / services

The node subscribes to:
- `/<robot>/<deploy_node>/action_chunk` (`std_msgs/String`, JSON). Fields:
  - `stamp_ns`: observation time;
  - `skipped`: rows already run when the chunk was merged;
  - `keys`, `rows`: the chunk;
  - `control_hz`;
  - `cameras`: name → topic;
  - `ee_frames`: side → `[tcp, reference]`;
  - `rotation`.

  The deploy node publishes it once per merged chunk (`sobits_vla_deploy/chunk_feed.py`).
- `/<robot>/<deploy_node>/status` (`sobits_interfaces/VlaStatus`).
- `/<robot>/robot_description`.
- `/tf`, `/tf_static`.
- `/<robot>/joint_states`.
- The pose-target topics and the camera topics above.

The node publishes nothing.

## Outputs

- A live viewer at `http://<bind_ip>:<web_port>`.
- Optional `.rrd` files, which open with `rerun <file>.rrd` or by dropping them on any Rerun web
  viewer.

## How to run

Start the node next to a deploy run, in sim or on the robot:

```
ros2 launch sobits_vla_visualization inference_viz.launch.py robot_name:=yubi_floating \
    save_dir:=~/colcon_ws/src/_recordings/viz \
    extra_cameras:="['/yubi_floating/head_camera/color/image_raw/compressed']"
```

The node runs in the shared pixi env (`rerun-sdk` lives in `pixi.toml`). Use `enable_gpu:=false`
for the cpu env. Viewing from another machine needs `bind_ip:=0.0.0.0`.

## How to test

```
cd src/sobits_vla_tools
pixi run -e gpu python -m pytest sobits_vla_visualization/test/ -q --ignore-glob='*test_flake8.py' --ignore-glob='*test_pep257.py' --ignore-glob='*test_copyright.py'
```

`test_chunk_track.py` covers chunk parsing, row timing, rotation helpers and gripper colouring.
The lint gate runs through `colcon test --packages-select sobits_vla_visualization`.
