#!/bin/bash
# Headless closed-loop race: upstream simulator + upstream planner + lap monitor. Options: see Dockerfile.
set -o pipefail
WS=/home/ddrx/f1tenth_ws
source /opt/ros/noetic/setup.bash
source "$WS/devel/setup.bash"
export PYTHONPATH="$PYTHONPATH:$WS/toolkit/casadi"

MODE=${MODE:-vpmpcc}
LAPS=${LAPS:-25}
RTF=${RTF:-}
DEMO_OUT=${DEMO_OUT:-$(mktemp -d)}
export DEMO_OUT MODE

HOME_DIR=/home/ddrx
PARAMS=BO_params_icra
TRACK=wheV1racing
if [ "$MODE" != vpmpcc ]; then
  HOME_DIR=$(mktemp -d)
  python3 "$WS/src/vpmpcc_demo/make_variant.py" "$MODE" "$WS" "$HOME_DIR" || exit 1
  PARAMS=BO_params_$MODE
  [ "$MODE" = mpcc ] && TRACK=wheV1center
fi

SIM=false
[ -n "$RTF" ] && SIM=true
echo "[demo] mode=$MODE params=$PARAMS track=$TRACK laps=$LAPS rtf=${RTF:-wall clock} out=$DEMO_OUT"

roslaunch vpmpcc_demo race.launch home_dir:="$HOME_DIR" params_file:="$PARAMS" track:="$TRACK" \
  laps:="$LAPS" sim_clock:="$SIM" rtf:="${RTF:-1.0}" 2>&1 | tee "$DEMO_OUT/roslaunch.log" \
  | grep -E --line-buffered '\[demo\]|Traceback|Error|ERROR' | uniq

if grep -q '"pass": true' "$DEMO_OUT/summary.json" 2>/dev/null; then
  echo "[demo] RESULT: PASS"
else
  echo "[demo] RESULT: FAIL"
  exit 1
fi
