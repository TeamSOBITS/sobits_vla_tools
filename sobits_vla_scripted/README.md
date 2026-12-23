# sobits_vla_scripted

Scripted MoveIt 2 pick (and, in later stages, place) episodes for SOBIT HOME and SOBIT LIGHT
(`--robot-config`), and scripted floating-rig picks for any hand. Object and
obstacle poses come from simulator ground truth; motions go through the standard
move_group interfaces with explicit, limit-clamped start states.

## Modules
- `moveit_client.py`: IK/FK, joint/pose planning (MoveGroup action, plan only), Cartesian
  paths (fraction check, velocity scaling), `execute_trajectory`; robot-agnostic.
- `planning_scene.py`: mesh/box/cylinder objects, attach/detach, allowed-collision edits.
- `scene.py`: simulator-agnostic ground-truth scene access over `simulation_interfaces` through
  sobits_sim_worlds' `SceneClient` (Isaac Sim, Gazebo, MuJoCo); what a simulator cannot answer comes
  from the config's `sim.static`.
- `robot_io.py`: FollowJointTrajectory moves (grip scalar, presets, posture resets).
- `pick_place_task.py`: phase machine `pregrasp -> approach -> grasp -> lift -> retreat -> hold`
  from a YAML task spec (grasp variants searched over azimuth/tilt/roll, group fallback).
- `run_pick.py`: episode loop (reset, scene rebuild, pick, score, JSONL log).
- `base_drive.py`: base moves through `cmd_vel` (holonomic or diff drive), closed loop on ground truth.
- `validity.py`: background collision check of the measured state against the planning scene.
- `recorder.py`: recording through `sobits_vla_rosbag_collection` (task update, `VlaCommand`, status) and
  the command mirror topics the converter reads as joint actions.
- `ros_util.py`, `transforms.py`: rclpy plumbing (sim-time waits), numpy transform helpers.
- `ee_rig.py`: `FloatingRig`, TCP motion (minimum-jerk, sim time) and grip of a floating end-effector rig
  (`<hand>_floating`), any hand: sides, TCPs, finger controllers and grip states from its robot descriptor.
- `waypoints.py`: waypoint player, one side's TCP poses (frames base / rest / object / current) and grip per step.
- `run_ee_pick.py`: scripted pick-and-lift with a floating rig in MuJoCo, Isaac Sim or Gazebo (JSONL log, optional
  recording through `sobits_vla_rosbag_collection`).

## Config
- `config/sobit_home_isaac.yaml`: groups, links, controllers, hand presets, start posture, scaling
  (also `sobit_home_mujoco`, `sobit_home_isaac_yubi`, `sobit_light_<gz|isaac|mujoco>`).
- `config/task_tomato_pick.yaml`: object, obstacles, robot start, grasp spec, budgets, score (also the
  `task_tomato_s*`, `task_tsort_*` tasks with their `reach_*` / `tsort_*` overlays).
  `--robot-config` / `--task-config` take a comma list: the base file first, then overlays.
- `config/<robot>.robot.yaml`: descriptor copies whose command topics point at the command mirror,
  for converting scripted recordings (`SOBITS_ROBOT_DESCRIPTOR_PATH`, conversion run only).
- `scripts/record_batch.sh`: one recorded batch of `run_pick` episodes with restarts on a stuck episode.
- `config/ee_pick_tomato_can.yaml`: floating-rig pick of the tomato can from the bookshelf (rest poses, object
  frame, steps, score); the same file for every hand and simulator.

## Run (stack from `sobit_home_bringup sim_minimal.launch.py simulator:=isaac enable_moveit:=true`)
```bash
colcon build --symlink-install --packages-select sobits_vla_scripted
ros2 run sobits_vla_scripted run_pick --episodes 10 --tag s1_pick --out-dir /tmp/scripted
```
Outputs: `<out>/logs/<tag>_<stamp>.log`, `<out>/logs/<tag>_<stamp>_episodes.jsonl` (one line
per episode: poses, IK variant, per-phase plan/exec times, success, failure_type, note) and
grasp-moment camera frames under `<out>/plots/`.

Failure taxonomy: grasp_miss | drop | collision | timeout | wrong_object | lift_error | other.

## Floating rig pick (any hand, MuJoCo / Isaac / Gazebo)
Stack: `<hand>_description sim_minimal.launch.py simulator:=<mujoco|isaac|gz> world_model:=rcw2026_arena
world_task:=sobits_vla_common/tomato_can_trashbin robot_coords_x:=-3.5 robot_coords_y:=1.178 robot_coords_Y:=-1.57`
(Gazebo: the same `GZ_PARTITION` in the rig's and the runner's shells).
```bash
ros2 run sobits_vla_scripted run_ee_pick --robot yubi_floating --episodes 10 --out-dir /tmp/ee_pick
ros2 run sobits_vla_scripted run_ee_pick --robot en02_op_floating --side right --record
```
Grip states (`open`, `close`, ...) are the hand group's `states` in its `<hand>.robot.yaml`; `upper` / `lower`
resolve 0.02 rad inside the URDF limit (a finger held at its hard limit while the hand moved oscillated in
Gazebo). A step's `grip` is a state name or a fraction (1 open .. 0 close). Isaac: the task is reset paused (a
body teleported while playing stays pinned). Success: the object rose by `score.lift_min` and its grasp point
moved with the TCP from `score.after_step` on (within `score.follow_tol`); failures `step:<name>`, `grasp_miss`,
`drop`, `reset`.
