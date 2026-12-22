#!/bin/bash
# Headless demo: TRIALS exploration missions with the paper's policy (see the Dockerfile header).
source /opt/ros/noetic/setup.bash
source /sandbox/devel/setup.bash
source /usr/share/gazebo/setup.sh
export GAZEBO_RESOURCE_PATH=/sandbox/gazebo_resources/worlds:$GAZEBO_RESOURCE_PATH
export GAZEBO_MODEL_PATH=/sandbox/gazebo_resources/models:/opt/gazebo_models:$GAZEBO_MODEL_PATH
export GAZEBO_MODEL_DATABASE_URI=""
HERE=$(dirname "$(readlink -f "$0")")
TRIALS=${TRIALS:-2}
METHOD=${METHOD:-silva_2024}
export MAP=${MAP:-sandbox}
WORLD=(world_name:=sandbox.world)
[ "$MAP" = large_map ] && WORLD=(world_name:=sandbox_large_scale.world x0:=-35 y0:=-116 x1:=-37 y1:=-116 x2:=-35 y2:=-114)
OUT=${OUT_DIR:-$(mktemp -d)}
RENDER=${RENDER:-auto}
if [ "$RENDER" = auto ]; then
  if ls /usr/lib/x86_64-linux-gnu/libEGL_nvidia.so.0 >/dev/null 2>&1; then RENDER=gpu; else RENDER=cpu; fi
fi
PREFIX=""
[ "$RENDER" = gpu ] && PREFIX="/opt/VirtualGL/bin/vglrun -d egl"
export DISPLAY=:99
Xvfb :99 -screen 0 1280x1024x24 +extension GLX > "$OUT/xvfb.log" 2>&1 &
XVFB=$!
sleep 2
echo "[demo] map=$MAP method=$METHOD trials=$TRIALS render=$RENDER max_rtf=${MAX_RTF:-1} out=$OUT"

pass=0
for t in $(seq 1 "$TRIALS"); do
  lab="${MAP}_${METHOD}_trial$t"
  export ROS_LOG_DIR="$OUT/ros_$lab"
  mkdir -p "$ROS_LOG_DIR"
  pids=()
  roslaunch "$HERE/sandbox_headless.launch" "${WORLD[@]}" gl_prefix:="$PREFIX" > "$OUT/$lab.sim.log" 2>&1 &
  pids+=($!)
  sleep 15
  # one roslaunch per robot, as src/scripts/spawn_robot.sh does
  for r in 0 1 2; do
    roslaunch multirobotexploration exploration_stack_bringup.launch robot_id:=$r robot_count:=3 \
        method:="$METHOD" > "$OUT/$lab.robot_$r.log" 2>&1 &
    pids+=($!)
  done
  python3 "$HERE/monitor.py" "$lab" "$OUT" 2> "$OUT/$lab.monitor.err" | tee "$OUT/$lab.result"
  [ "${PIPESTATUS[0]}" -eq 0 ] && pass=$((pass + 1))
  for ((i = ${#pids[@]} - 1; i >= 0; i--)); do kill -INT "${pids[$i]}" 2>/dev/null; done
  # a roslaunch interrupted while it is starting may not end by itself
  (sleep 40; kill -KILL "${pids[@]}") 2>/dev/null &
  guard=$!
  wait "${pids[@]}" 2>/dev/null
  kill "$guard" 2>/dev/null
  sleep 3
done
kill "$XVFB" 2>/dev/null
if [ "$pass" -eq "$TRIALS" ]; then echo "[demo] RESULT: PASS ($pass/$TRIALS trials)"; exit 0; fi
echo "[demo] RESULT: FAIL ($pass/$TRIALS trials passed)"
exit 1
