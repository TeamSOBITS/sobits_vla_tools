#!/bin/bash
# Record one batch of scripted episodes (container, stack + collection node up).
# usage: record_batch.sh <bag_dir> <seed> <first_episode> <max_episodes> <successes> [extra run_pick args]
# run_pick exit codes: 0 done, 2 collection node dead, 3 stuck episode (restart with --resume),
# 4 low disk, 5 repeated exceptions, 6 physics invalid (restart the simulator); anything but 3
# ends the batch.
set -u
BAG_DIR=$1; SEED=$2; FIRST=$3; MAXEP=$4; N=$5; shift 5
CFG=$HOME/colcon_ws/install/sobits_vla_scripted/share/sobits_vla_scripted/config
# Comma list -> paths: bare names are taken from $CFG, absolute paths are kept.
cfg_list(){ local out="" f; IFS=',' read -ra L <<< "$1"; for f in "${L[@]}"; do
  [[ "$f" == /* ]] || f="$CFG/$f"; out="${out:+$out,}$f"; done; echo "$out"; }
# TASK_CONFIG / ROBOT_CONFIG: base first, then overlays (default SOBIT HOME, task S7).
TASK=$(cfg_list "${TASK_CONFIG:-task_tomato_s7.yaml}")
ROBOT=$(cfg_list "${ROBOT_CONFIG:-sobit_home_isaac.yaml}")
for attempt in $(seq 1 20); do
  ros2 run sobits_vla_scripted run_pick --robot-config "$ROBOT" --task-config "$TASK" \
    --seed "$SEED" --first-episode "$FIRST" --episodes "$MAXEP" --until-successes "$N" \
    --shake 0 --record --resume --bag-dir "$BAG_DIR" --tag "${TASK_TAG:-s7_batch}" --out-dir "$BAG_DIR/runs" "$@"
  rc=$?
  echo "$(date -Is) run_pick exit $rc (restart $attempt)" >> "$BAG_DIR/progress.log"
  [ "$rc" -eq 3 ] || exit "$rc"
done
exit 3
