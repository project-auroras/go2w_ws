#!/usr/bin/env bash
# Replay a navigation bag through EasyNav's localizer and measure its lag against FAST-LIO.
# Runs in the PC container (ws in /ws), on its own DDS domain and localhost only, so the
# controller's /cmd_vel can never reach the robot.
#
#   scripts/validation/replay_localizer.sh bags/2026-11-30_10-41-24_nav config/easynav_real.params.yaml
#   scripts/validation/replay_localizer.sh <bag> <params> --restamp   # stamps = NX receive time
#
# To try a localizer config: copy config/easynav_real.params.yaml, change localizer_node, pass it.
# Output: bags/<bag>_replay_<params name>[_restamp]/ with /tf and /odom, and the lag report.
set -eo pipefail
BAG=${1%/}; PARAMS=$2; RESTAMP=$3
[ -d "$BAG" ] && [ -f "$PARAMS" ] || { sed -n 2,10p "$0"; exit 1; }

export ROS_DOMAIN_ID=${REPLAY_DOMAIN_ID:-77} ROS_LOCALHOST_ONLY=1
source /ws/install/setup.bash
cd /ws
NAME=$(basename "$PARAMS" .yaml)${RESTAMP:+_restamp}
IN=/tmp/replay_in_$(basename "$BAG")${RESTAMP:+_restamp}
OUT=${BAG}_replay_${NAME}
SIM=/tmp/replay_${NAME}.yaml

# input bag without the robot's map->odom (cached)
[ -d "$IN" ] || python3 scripts/validation/strip_tf.py "$BAG" "$IN" $RESTAMP
sed 's/use_sim_time: false/use_sim_time: true/' "$PARAMS" > "$SIM"

cleanup() { pkill -INT -f 'ros2 bag record' || true; pkill -INT -f system_main || true; }
trap cleanup EXIT
pkill -f system_main || true
ros2 run easynav_system system_main --ros-args --params-file "$SIM" > /tmp/replay_easynav.log 2>&1 &
sleep 4
rm -rf "$OUT"
ros2 bag record -o "$OUT" /tf /tf_static /odom /global_odometry/filtered /localizer_node/odom/robot_pose > /tmp/replay_record.log 2>&1 &
sleep 2
ros2 bag play "$IN" --clock 50 > /tmp/replay_play.log 2>&1
sleep 2
cleanup; trap - EXIT; sleep 2
echo "== $OUT (EasyNav log: /tmp/replay_easynav.log)"
python3 scripts/validation/localizer_lag.py "$OUT" --plot "$OUT/localizer_lag.png" 2>&1 | grep -v INFO
