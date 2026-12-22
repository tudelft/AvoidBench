#!/bin/bash
# Usage: run_demo.sh env [maps] ["indoor outdoor"]  |  agile [maps] [trials] [seed]  |  shell
set -o pipefail
MODE="${1:-env}"
OUT="${OUT_DIR:-/out}"
if [ ! -w "$OUT" ]; then OUT="$(mktemp -d)"; echo "[demo] /out is not writable, results in $OUT"; fi
DEMO="$(cd "$(dirname "$0")" && pwd)"
source /ws/devel/setup.bash
export ROSCONSOLE_STDOUT_LINE_BUFFERED=1 PYTHONUNBUFFERED=1 ROS_LOG_DIR="$OUT/roslog"
PARAMS=/ws/src/avoidbench/avoid_manage/params
UNITY="${UNITY_PLAYER:-/ws/src/avoidbench/unity_scene/AvoidBench/AvoidBench.x86_64}"

export DISPLAY=:99
Xvfb :99 -screen 0 1280x1024x24 +extension GLX >"$OUT/xvfb.log" 2>&1 &
XVFB=$!
sleep 2
export VGL_DISPLAY=egl
echo "[demo] $(vglrun glxinfo -B 2>/dev/null | grep 'OpenGL renderer')"

start_unity() {
  # The player defaults to ports 10253/10254 in the published Unity source; the bridge binds 10255/10256.
  vglrun "$UNITY" -force-glcore -input-port 10255 -output-port 10256 -logFile "$OUT/unity_$1.log" >/dev/null 2>&1 &
  UNITY_PID=$!
}
stop_unity() { kill "$UNITY_PID" 2>/dev/null; wait "$UNITY_PID" 2>/dev/null; }
finish() { stop_unity; kill "$XVFB" 2>/dev/null; }
trap finish EXIT

case "$MODE" in
env)
  MAPS="${2:-30}"; SCENES="${3:-indoor outdoor}"; STATUS=0
  # Indoor: the repository's file as it is. Outdoor: the radius interval given in the paper, [2.3, 5.8] m.
  python3 "$DEMO/make_config.py" "$PARAMS/task_indoor.yaml" "$OUT/env_indoor.yaml"
  python3 "$DEMO/make_config.py" "$PARAMS/task_outdoor.yaml" "$OUT/env_outdoor.yaml" \
    mission.radius_origin=2.3 mission.radius_area=3.5
  for SCENE in $SCENES; do
    start_unity "$SCENE"
    python3 "$DEMO/env_metrics.py" "$SCENE" "$OUT/env_$SCENE.yaml" "$OUT/env_$SCENE.csv" --maps "$MAPS" \
      | tee "$OUT/env_$SCENE.log" | grep --line-buffered -E '^\[(map|cloud|demo)\]'
    [ "${PIPESTATUS[0]}" -eq 0 ] || STATUS=1
    stop_unity
  done
  [ "$STATUS" -eq 0 ] && echo "[demo] RESULT: PASS" || echo "[demo] RESULT: FAIL"
  exit "$STATUS" ;;
agile)
  MAPS="${2:-10}"; TRIALS="${3:-4}"; SEED="${4:-128}"
  # 91 deg is the camera of the Agile-Autonomy release (and of the published camera_info); radius from the paper.
  cp "$PARAMS/task_outdoor.yaml" "$OUT/task_outdoor.orig.yaml"
  python3 "$DEMO/make_config.py" "$OUT/task_outdoor.orig.yaml" "$PARAMS/task_outdoor.yaml" \
    flight_number="$MAPS" mission.trials="$TRIALS" mission.seed="$SEED" camera.fov=91.0 \
    mission.radius_origin=2.3 mission.radius_area=3.5
  cp "$PARAMS/task_outdoor.yaml" "$OUT/agile_task.yaml"
  RESULT="$AVOIDBENCH_PATH/avoidmetrics/data/metrics_out.txt"; rm -f "$RESULT"
  python3 "$DEMO/run_agile.py" "$DEMO/agile.launch" "$OUT" "$RESULT" "$((MAPS * TRIALS))" "$UNITY"
  cp "$RESULT" "$OUT/agile_metrics.txt"
  python3 "$DEMO/agile_result.py" "$OUT/agile_metrics.txt" "$TRIALS" "$((MAPS * TRIALS))" | tee "$OUT/agile_result.log"
  exit "${PIPESTATUS[0]}" ;;
shell) exec bash ;;
*) echo "unknown mode $MODE"; exit 64 ;;
esac
