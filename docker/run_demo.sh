#!/bin/bash
# Headless MRIO demo: run the full 2-stage pipeline, then stage 2 alone (no IMU bias
# compensation) on the same synthetic drive, and print a comparison + "[demo] RESULT: PASS|FAIL".
# The verdict is that of the full MRIO run; the stage-2-only run is reported for comparison.
set -u
OUT="${MRIO_DEMO_OUT:-$(mktemp -d -t mrio_demo_XXXXXX)}"
export MRIO_DEMO_OUT="$OUT"
mkdir -p "$OUT"

status=0
for stage1 in true false; do
    echo "[demo] === ros2 launch demo.launch.py stage1:=${stage1} ==="
    ros2 launch /ws/src/MRIO/docker/demo.launch.py "stage1:=${stage1}" 2>&1 | tee "$OUT/launch_stage1_${stage1}.log" \
        | grep -E '\[demo\]|Traceback|Error|error|Exception|mrio_demo_sim' || true
    if [ "$stage1" = true ] && ! grep -q '"pass": true' "$OUT/mrio_metrics.json" 2>/dev/null; then
        status=1
    fi
done

python3 - "$OUT" <<'PY'
import json, os, sys
out = sys.argv[1]
runs = {}
for tag in ("mrio", "stage2_only"):
    p = os.path.join(out, f"{tag}_metrics.json")
    if os.path.exists(p):
        with open(p) as f:
            runs[tag] = json.load(f)
keys = ["final_err_m", "final_drift_pct", "ate_rmse_m", "yaw_rmse_deg", "stage2_vx_rmse",
        "egovel_vx_rmse", "imu_raw_acc_x_mean_err", "stage1_acc_x_mean_err", "imu_only_final_err_m",
        "map_points"]
print("[demo] ==== summary (synthetic loop, accel bias %s m/s^2, Doppler sigma %s m/s) ===="
      % (os.environ.get("MRIO_SIM_ACC_BIAS", "0.08"), os.environ.get("MRIO_SIM_DOPPLER_SIGMA", "0.03")))
print("[demo] %-24s %14s %14s" % ("metric", "MRIO", "stage2 only"))
for k in keys:
    vals = []
    for tag in ("mrio", "stage2_only"):
        v = runs.get(tag, {}).get(k, "-")
        vals.append("%.4f" % v if isinstance(v, float) else str(v))
    print("[demo] %-24s %14s %14s" % (k, vals[0], vals[1]))
PY

if [ "$status" -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit "$status"
