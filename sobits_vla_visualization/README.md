# sobits_vla_visualization

## Purpose

Inference visualizer for the deploy stage: shows what the policy *predicted* next to what the robot
*did*, in a [Rerun](https://rerun.io) web viewer. Per episode you can scrub through:

- **3D scene** (view frame = `fixed_frame`, default `base_footprint`; the eye starts aimed at the
  TCPs):
  - robot model from `robot_description`, posed by live TF;
  - **latest predicted chunk** per EE: a path shaded light (first row) to dark (last row), one dot
    per row coloured by the predicted gripper (red = closed end of the joint range, green = open
    end), a labelled marker where the gripper is predicted to open or close, and TCP axes at the
    first and last rows;
  - **progress** through that chunk: rows already due greyed out, the row due now (big orange
    dot), and a red line from it to the measured TCP (the tracking error, in 3D);
  - the previous chunks as pale lines (older = paler);
  - the **sent** TCP trail (blue): what the robot was actually asked for after the deploy
    clamp / ramp;
  - the **measured** TCP trail (magenta), from TF;
  - trails fade with age; lines and dots keep their on-screen width at any zoom;
  - **model state** (cyan dot): the TCP the policy was told it had when the chunk was inferred;
  - **ghost** (see-through blue robot): the robot posed by the chunk's last row (`ghost:=end`) or
    the row due now (`ghost:=due`), by forward kinematics on the URDF. Floating hands are solved
    from the predicted TCP pose. EE-space chunks on servo arms have no ghost (that would need IK).
    Its meshes are the URDF's STL visuals and primitives, decimated to a fixed triangle budget;
    other mesh formats (DAE covers on SOBIT HOME) are left out;
  - collision geometry is not sent (it has no material and would cover the visual colours).
- **Camera panels**: the model's input cameras, taken from the chunk feed (compressed, raw and
  depth images), plus any `extra_cameras` (e.g. a third-person view).
- **Plot tabs**:
  - *tracking*: per EE, chunk row due − measured, sent − measured, and due − sent (how much the
    deploy clamp holds back); gripper predicted / sent / measured;
  - *chunks*: inference latency (merge − observation), rows already run at merge, chunk period;
    the jump between the new and the replaced chunk at the merge instant; model state − TF at the
    observation time (stale or wrong proprioception shows here);
  - *TCP xyz*: predicted (dashed) vs measured per axis;
  - *joints*: predicted / sent / measured for every joint the chunk moves (shown for joint-space
    models);
  - *base*: predicted / sent base velocities (shown when the chunk drives the base).
- **Event log**: episode start, and stop with its outcome.

The TCP of a joint-space chunk comes from forward kinematics (`kinematics.py`, numpy, no extra
dependency), so EE plots work for SOBIT HOME, the floating rigs and any robot with a URDF: the
deploy feed names the EE frames (`ee_frames`) and the joint-states topic.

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
- `kinematics.py`: URDF forward kinematics (revolute, prismatic, mimic, floating joints).
- `ghost_mesh.py`: URDF visual meshes (STL, primitives) as arrays, decimated, for the ghost.
- `rerun_scene.py`: layout and logging.

## Parameters

| name | default | meaning |
|---|---|---|
| `robot` | `yubi_floating` | robot namespace |
| `deploy_node` | `sobits_vla_deploy` | deploy node name (feeds `~/action_chunk`, `~/status`) |
| `fixed_frame` | `base_footprint` | 3D view and trail frame |
| `extra_cameras` | `['']` | extra image topics (raw or `.../compressed`) |
| `view_distance` | `0.7` | start distance [m] of the 3D eye from the TCPs |
| `ghost` | `end` | ghost robot at the last chunk row (`end`), the row due now (`due`), or `off` |
| `robot_description_topic` | `/{robot}/robot_description` | URDF topic |
| `joint_states_topic` | `''` | measured joints; `''` = the topic the deploy feed names |
| `trail_s` | `8.0` | trail length [s] |
| `history_chunks` | `4` | previous chunks kept per EE |
| `image_hz` / `tick_hz` | `10` / `20` | camera and measured-TCP logging rates |
| `save_dir` | `''` | write one `.rrd` per episode |
| `bind_ip` / `web_port` / `grpc_port` | `127.0.0.1` / `9090` / `9876` | viewer endpoints |

## Topics / services

The node subscribes to:
- `/<robot>/<deploy_node>/action_chunk` (`std_msgs/String`, JSON), once per merged chunk. Fields:
  - `stamp_ns`: observation time; `merged_ns`: merge time;
  - `skipped`: rows already run when the chunk was merged;
  - `keys`, `rows`: the chunk;
  - `state`: the observation state the model was given;
  - `control_hz`, `rotation`, `joint_states_topic`;
  - `cameras`: name → topic;
  - `ee_frames`: side → `[tcp, reference]`.
- `/<robot>/<deploy_node>/action_sent` (`std_msgs/String`, JSON), once per control tick: `sent`
  (the clamped command, servo targets as `ee.<side>.*`) and `measured` (joint state).

  Both come from `sobits_vla_deploy/chunk_feed.py` and are only published while someone
  subscribes.
- `/<robot>/<deploy_node>/status` (`sobits_interfaces/VlaStatus`).
- The robot description topic, `/tf`, `/tf_static`, the joint-states topic and the camera topics.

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
ros2 launch sobits_vla_visualization inference_viz.launch.py robot_name:=sobit_home
```

The node runs in the shared pixi env (`rerun-sdk` lives in `pixi.toml`). Use `enable_gpu:=false`
for the cpu env. Viewing from another machine needs `bind_ip:=0.0.0.0`.

## How to test

```
cd src/sobits_vla_tools
pixi run -e gpu python -m pytest sobits_vla_visualization/test/ -q --ignore-glob='*test_flake8.py' --ignore-glob='*test_pep257.py' --ignore-glob='*test_copyright.py'
```

`test_chunk_track.py` covers chunk parsing, row timing, rotation helpers and gripper colouring;
`test_kinematics.py` covers FK chains, revolute / prismatic / mimic / floating joints;
`test_ghost_mesh.py` covers STL reading, primitives, visual origins and decimation.
The lint gate runs through `colcon test --packages-select sobits_vla_visualization`.
