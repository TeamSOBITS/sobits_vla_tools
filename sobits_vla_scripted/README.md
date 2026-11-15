# sobits_vla_scripted

Scripted MoveIt 2 pick (and, in later stages, place) episodes for SOBIT HOME. Object and
obstacle poses come from simulator ground truth; motions go through the standard
move_group interfaces with explicit, limit-clamped start states.

## Modules
- `moveit_client.py`: IK/FK, joint/pose planning (MoveGroup action, plan only), Cartesian
  paths (fraction check, velocity scaling), `execute_trajectory`; robot-agnostic.
- `planning_scene.py`: mesh/box/cylinder objects, attach/detach, allowed-collision edits.
- `scene.py`: simulator interface (`SimScene`) with the Isaac backend over
  `simulation_interfaces`; add a Gazebo backend by implementing `SimScene`.
- `robot_io.py`: FollowJointTrajectory moves (grip scalar, presets, posture resets).
- `pick_place_task.py`: phase machine `pregrasp -> approach -> grasp -> lift -> retreat -> hold`
  from a YAML task spec (grasp variants searched over azimuth/tilt/roll, group fallback).
- `run_pick.py`: episode loop (reset, scene rebuild, pick, score, JSONL log).

## Config
- `config/sobit_home_isaac.yaml`: groups, links, controllers, hand presets, start posture, scaling.
- `config/task_tomato_pick.yaml`: object, obstacles, robot start, grasp spec, budgets, score.

## Run (stack from `sobit_home_bringup sim_minimal.launch.py simulator:=isaac enable_moveit:=true`)
```bash
colcon build --symlink-install --packages-select sobits_vla_scripted
ros2 run sobits_vla_scripted run_pick --episodes 10 --tag s1_pick --out-dir /tmp/scripted
```
Outputs: `<out>/logs/<tag>_<stamp>.log`, `<out>/logs/<tag>_<stamp>_episodes.jsonl` (one line
per episode: poses, IK variant, per-phase plan/exec times, success, failure_type, note) and
grasp-moment camera frames under `<out>/plots/`.

Failure taxonomy: grasp_miss | drop | collision | timeout | wrong_object | lift_error | other.
