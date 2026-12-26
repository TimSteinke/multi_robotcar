#!/bin/bash
# Plays the RobotCar sample as two agents and checks what they published.
set -eo pipefail
source /ws/devel/setup.bash
set -u
RATE="${RATE:-0.2}"
OUT="${OUT:-$(mktemp -d)}"
here="$(dirname "$(readlink -f "$0")")"
stamps="$(find /data -maxdepth 3 -name stereo.timestamps -print -quit 2>/dev/null || true)"
if [[ -z "$stamps" ]]; then
  echo "No dataset in /data: run docker/fetch_data.py <data> and add -v <data>:/data:ro"
  exit 2
fi
dataset="$(dirname "$stamps")"
first="$(cut -d' ' -f1 "$dataset"/{mono_left,mono_right,mono_rear,stereo,velodyne_left,velodyne_right}.timestamps | sort -n | sed -n 1p)"
until=$((first + 115000000))
slow=true
[[ "$RATE" == "1.0" || "$RATE" == "1" ]] && slow=false
echo "[demo] dataset $(basename "$dataset"), until $until, playback rate $RATE"
export ROS_LOG_DIR="$OUT/roslog"
timeout 2700 roslaunch player_demo two_agents.launch dataset:="$dataset" \
  until:="$until" out:="$OUT" rate:="$RATE" slow:="$slow" 2>&1 | tee "$OUT/roslaunch.log" || true
crashed="$(grep -a 'process has died.*exit code -' "$OUT/roslaunch.log" | grep -ao 'robotcar_[01]/radar_robotcar_player' | sort -u | wc -l || true)"
echo "[demo] players that crashed when the data ended: $crashed of 2 (reported, not judged)"
python3 "$here/check.py" "$dataset" "$OUT" "$until"
