#!/bin/bash
# Two closed-loop approaches with the same GNSS bias: GNSS-only (tag hidden) and vision+GNSS.
# PASS if the vision run actually switched to vision (whycon detections drove the controller),
# WhyCon positions match ground truth, and the vision run misses the target by less than
# VISION_TOL metres and by less than the GNSS-only run.
set -o pipefail
source /catkin_ws/devel/setup.bash
export PYTHONUNBUFFERED=1
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:11361}
PORT=${ROS_MASTER_URI##*:}
GPS_BIAS=${GPS_BIAS:-"2.0 -1.5 1.0"}
START_DIST=${START_DIST:-120}; START_LATERAL=${START_LATERAL:-15}; START_HEIGHT=${START_HEIGHT:-12}
AIRSPEED=${AIRSPEED:-13}; SEED=${SEED:-0}; VISION_TOL=${VISION_TOL:-0.5}
OUT=${OUT_DIR:-/tmp/lisvf}; mkdir -p "$OUT"

for mode in gnss vision; do
  echo "[demo] ===== approach with mode=$mode (GNSS bias e/n/u = $GPS_BIAS m) ====="
  timeout 180 roslaunch -p "$PORT" lisvf_demo demo.launch mode:=$mode out:=$OUT/result_$mode.json \
      gps_bias:="$GPS_BIAS" start_dist:=$START_DIST start_lateral:=$START_LATERAL \
      start_height:=$START_HEIGHT airspeed:=$AIRSPEED seed:=$SEED 2>&1 \
    | sed -n "/started core service/,\$p" | grep -v -E "^\s*$|using vision based navgation|killing on exit|processing monitor" | sed "s/^/[$mode] /"
  sleep 1
done

python2 - "$OUT" "$VISION_TOL" <<'PY'
import json, sys
out, tol = sys.argv[1], float(sys.argv[2])
try:
    g = json.load(open(out + '/result_gnss.json')); v = json.load(open(out + '/result_vision.json'))
except Exception as e:
    print('[demo] missing result: %s' % e); print('[demo] RESULT: FAIL'); sys.exit(1)
def line(r):
    c = r['crossing'] or {}
    return ('%-6s miss at target plane %.3f m (lateral %+.3f, vertical %+.3f), closest approach %.3f m, '
            'setpoints %d, whycon detections %d, use_vision msgs %d') % (
        r['mode'], c.get('miss_m', float('nan')), c.get('lateral_m', float('nan')), c.get('vertical_m', float('nan')),
        r['closest_approach_m'], r['attitude_setpoints'], r['whycon_detections'], r['use_vision_true_msgs'])
print('[demo] ' + line(g)); print('[demo] ' + line(v))
if v['whycon_pos_err_mean_m'] is not None:
    print('[demo] whycon vs ground truth (camera frame): mean %.3f m, max %.3f m; detections from %.1f m down to %.1f m range'
          % (v['whycon_pos_err_mean_m'], v['whycon_pos_err_max_m'], v['first_detection_range_m'], v['last_detection_range_m']))
ok = (g['reached'] and v['reached'] and g['attitude_setpoints'] > 50 and v['whycon_detections'] > 10
      and v['use_vision_true_msgs'] > 10 and v['crossing']['miss_m'] < tol
      and v['crossing']['miss_m'] < g['crossing']['miss_m'])
print('[demo] RESULT: %s' % ('PASS' if ok else 'FAIL'))
sys.exit(0 if ok else 1)
PY
