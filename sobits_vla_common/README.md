# sobits_vla_common

## Purpose

The shared hub for the VLA tools pipeline: robot descriptors, the ROS
parameter-schema loader, the LeRobot version-compat seam, gamepad input, and
world-reset. Every other package (`sobits_vla_rosbag_collection`,
`sobits_vla_rosbag_conversion`, `sobits_vla_training`, `sobits_vla_deploy`,
`sobits_vla_scripted`, `sobits_vla_visualization`) depends on this one; it depends on none of them.
It sits "below" the rosbag → dataset → training → deploy → eval pipeline,
supplying the config/robot-descriptor plumbing every stage reads.

## Nodes / executables

| Executable | Language | Role |
|---|---|---|
| `gamepad_clt_node` | C++ | Translates `/joy` button presses into `sobits_interfaces/srv/VlaCommand` requests against the collection or deploy stage. |

The world reset node the collection/deploy stages start between episodes is
sobits_sim_worlds' `world_reset_node.py` (`~/reset_simulation`,
`simulation_interfaces/srv/ResetSimulation`); its parameters are this package's
`config/world_reset_<robot>.yaml` (robot reset pose, wheel straightening,
backend) and `world_reset.task`, one task of `config/tasks/` here
(`sobits_vla_common/<task>`, one task per file; sobits_sim_worlds ADR 0003).

None of these are meant to be run standalone in production — they are
brought up by the collection/deploy launch files (see those packages'
READMEs).

## Robot descriptor

`robot_descriptor.load_robot_descriptor(robot_id, overrides=None)` loads
`<robot_id>_description/config/<robot_id>.robot.yaml` through
`sobits_robot_descriptor` and applies `config/robot_overrides_<robot_id>.yaml`
(VLA-only values keyed by descriptor names), with a stage's `robot_overrides`
block deep-merged on top:

```yaml
descriptor_package: sobit_home_description   # only when it is not <robot_id>_description
groups:      {<group>: {active, max_joint_delta, relative_exclude, features}}
mobile_base: {active, features, max_vel_x/y/z/theta, linear_deadband, angular_deadband}
cameras:     {<camera>: {active, compressed, encoding, depth: {active, compressed, encoding}}}
ee:          {<ee>: {active}}
```

Defaults: groups/colour cameras/ee active, `features` = joint names,
`max_joint_delta`/`max_vel_*`/deadbands 0, `compressed` when a compressed topic
exists, depth inactive. A depth stream appears as the camera entry
`<camera>_depth` (`is_depth`). Unknown names or keys raise.

## Parameters

`sobits_vla_common/param_schema.py` is the schema loader every other
package's node uses (`declare_from_schema(node, SCHEMA)` /
`read_schema(node, SCHEMA)` / `validate_config(SCHEMA, yaml_path)`) — see
`sobits_vla_common/sobits_vla_common/param_schema.py`. This package's own
nodes:

- `gamepad_clt.cpp` — hand-declared (C++, no schema loader yet):
  `gamepad.command_service`, `gamepad.controller`,
  `gamepad.button_cooldown_duration`, `gamepad.deploy_service_match`, plus a
  per-controller `gamepad.<controller>.button_mapping.*` tree. DualShock 4 uses
  the D-pad: up record / pause / resume (deploy: play / stop), down save, or
  delete once stopped, left reset. Holding a button does not repeat it.
- `config/keyboard_joy.yaml` — key map of `keyboard_joy` for recording: the robot keys of `sobits_teleop` plus
  t record / pause / resume (deploy: play / stop), g save or delete, b reset. It uses the `dualshock4` mapping, so set
  `gamepad.controller: dualshock4`. The deploy launches load it; for recording, pass it to teleop:

  ```bash
  ros2 launch sobits_teleop sobits_teleop.launch.py robot_name:=sobit_home device:=keyboard \
    keyboard_config:=$(ros2 pkg prefix --share sobits_vla_common)/config/keyboard_joy.yaml
  ```

- `config/world_reset_<robot>.yaml` — parameters of sobits_sim_worlds' `world_reset_node.py` (schema in
  `sobits_sim_worlds/randomization/world_reset_node.py`): the robot side (joint reset poses, wheel straightening,
  backend) and `world_reset.task`, the task it places: a sobits_sim_worlds `config/tasks/` name, or
  `sobits_vla_common/<task>` for this package's own `config/tasks/` (the SOBIT HOME and YUBI tasks, one task per
  file; sobits_sim_worlds ADR 0003).

`sobits_vla_common/layered_config.py` resolves the layered stage configs: a
file with a top-level `extends:` (a stem in the stage package's `config/`, or a
path relative to the file) is merged onto its base and written to
`~/.cache/sobits_vla/configs/`; plain files come back unchanged. The deploy,
collection, conversion and training launches and the world reset configs go
through it (format: sobits_vla_deploy's README, "Configs").

## Topics / services

Owner-private naming: a node advertises `~/<channel>`, which resolves to
`/<node_name>/<channel>` bare or `/<robot>/<node_name>/<channel>`
namespaced. Consumers address it by the owner's relative name,
`<owner_node>/<channel>`.

| Node | Advertises | Consumes |
|---|---|---|
| `gamepad_clt_node` | — | `joy` (`sensor_msgs/Joy`, robot I/O, absolute via remap); also `<owner>/status` (`VlaStatus`, both stages) to follow the stage state (auto-save, terminal calls); `gamepad.command_service` param, e.g. `sobits_vla_deploy/command` or `vla_rosbag_collection/command` |
| `world_reset_node` (sobits_sim_worlds) | `~/reset_simulation` (`simulation_interfaces/srv/ResetSimulation`: `SCOPE_STATE` resets robot and task, `SCOPE_SPAWNED` removes the task's objects) | robot joint topics from its world_reset config (absolute) |

## Outputs

This package writes no dataset/model/log artifacts of its own — see the
per-package Outputs sections for the `output_root()` convention
(`sobits_vla_common/sobits_vla_common/output_root.py`) that conversion, training, and deploy's
`eval/` use to resolve their own output roots.

## How to run

```
ros2 run sobits_vla_common gamepad_clt_node --ros-args -p gamepad.command_service:=vla_rosbag_collection/command
```

In practice these are brought up by `rosbag_collection.launch.py` /
`sobits_vla_deploy.launch.py` in their own packages, not run standalone.

## How to test

```
# Inside the jazzy_sobit_home_2_moveit_ws container:
cd ~/colcon_ws
source /opt/ros/jazzy/setup.bash && source install/setup.bash
colcon test --packages-select sobits_vla_common --test-result-base build/sobits_vla_common
colcon test-result --test-result-base build/sobits_vla_common

# Pure-Python unit tests directly via pixi (no colcon rebuild needed):
cd src/sobits_vla_tools
pixi run -e gpu python -m pytest sobits_vla_common/test/ -q
```
