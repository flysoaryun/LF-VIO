#!/bin/bash
# Headless LF-VIO demo: replay a PALVIO bag (up-looking panoramic annular camera + IMU) through
# feature_tracker + vins_estimator, then compute the ATE against the Vicon ground truth.
# The LF-VIO initialization uses RANSAC seeded from std::random_device, so runs differ; the demo
# repeats the run DEMO_RUNS times and reports every run.
# The upstream mindvision.yaml has freq: 10 (feature publishing throttled to 10 Hz). On the 15 Hz
# PALVIO bags this drops every 3rd frame and the estimator diverged in ~70% of our runs; the demo
# therefore sets freq: 0 (use every frame, DEMO_FREQ) which gave 0.08-0.11 m ATE on ID06.
# Env: DEMO_BAG (default /data/ID06.bag), DEMO_RATE (rosbag play rate, default 0.25),
#      DEMO_RUNS (default 3), DEMO_ATE_MAX (per-run success threshold on ATE RMSE, default 0.3 m),
#      DEMO_FREQ (feature_tracker freq, default 0 = every frame; upstream config: 10),
#      DEMO_SED (extra sed expression applied to the YAML config), ROS_MASTER_PORT (11311).
# RESULT: PASS if every run reaches ATE RMSE < DEMO_ATE_MAX.
set -u
source /opt/ros/${ROS_DISTRO}/setup.bash
source /root/catkin_ws/devel/setup.bash

BAG=${DEMO_BAG:-/data/ID06.bag}
RATE=${DEMO_RATE:-0.25}
RUNS=${DEMO_RUNS:-3}
ATE_MAX=${DEMO_ATE_MAX:-0.3}
FREQ=${DEMO_FREQ:-0}
PORT=${ROS_MASTER_PORT:-11311}
export ROS_MASTER_URI=http://localhost:${PORT}
export ROS_HOSTNAME=localhost
W=/tmp/lfvio
SRC=/root/catkin_ws/src/VINS-Mono
mkdir -p $W

if [ ! -f "$BAG" ]; then
  echo "[demo] bag $BAG not found. Mount the PALVIO dataset, e.g. -v <dir with ID06.bag>:/data:ro"
  echo "[demo] (download on the host: docker/fetch_data.sh <dir>)"
  echo "[demo] RESULT: FAIL"; exit 1
fi

echo "[demo] bag: $BAG  rate: $RATE  runs: $RUNS  tracker freq: $FREQ  master port: $PORT"
roscore -p $PORT > $W/roscore.log 2>&1 &
CORE=$!
until rostopic list > /dev/null 2>&1; do sleep 0.5; done

NPASS=0; SUMMARY=""
for r in $(seq 1 $RUNS); do
  OUT=$W/run$r; mkdir -p $OUT; rm -f $OUT/stamped_traj_estimate.txt
  # Upstream config with the output path (authors' home dir) and the tracker freq changed.
  sed -e "s#^output_path:.*#output_path: \"$OUT/\"#" -e "s#^freq: 10 #freq: $FREQ #" \
      $SRC/config/mindvision/mindvision.yaml > $W/mindvision.yaml
  [ -n "${DEMO_SED:-}" ] && sed -i -e "$DEMO_SED" $W/mindvision.yaml && echo "[demo] config edit: $DEMO_SED"

  echo "[demo] ===== run $r/$RUNS ====="
  roslaunch /docker/demo/lfvio_headless.launch config_path:=$W/mindvision.yaml > $OUT/vio.log 2>&1 &
  LPID=$!
  sleep 5
  rosbag play -q -r $RATE "$BAG" --topics /mavros/imu/data /mindvision/mindvision/left/image_mono > /dev/null 2>&1
  sleep 5
  kill -INT $LPID; wait $LPID 2>/dev/null

  grep -E "Initialization finish|failure detection" $OUT/vio.log | sed 's/\x1b\[[0-9;]*m//g' | head -5
  N=$( [ -f $OUT/stamped_traj_estimate.txt ] && wc -l < $OUT/stamped_traj_estimate.txt || echo 0)
  echo "[demo] run $r: estimated poses written: $N"
  ATE=nan
  if [ "$N" -ge 10 ]; then
    python /docker/demo/eval_ate.py "$BAG" /vicon/pal/pal $OUT/stamped_traj_estimate.txt | tee $OUT/ate.txt
    ATE=$(awk '/ATE_RMSE/{print $3}' $OUT/ate.txt)
  fi
  if python -c "import sys; a=float('$ATE'); sys.exit(0 if a==a and a < $ATE_MAX else 1)"; then
    V=ok; NPASS=$((NPASS+1)); else V=diverged; fi
  echo "[demo] run $r: ATE RMSE $ATE m ($N poses) -> $V"
  SUMMARY="$SUMMARY run$r=${ATE}m($V)"
  [ -d /results ] && mkdir -p /results/run$r && cp $OUT/* /results/run$r/ 2>/dev/null
done
kill $CORE 2>/dev/null

echo "[demo] summary:$SUMMARY  (paper, Table II, LF-VIO on ID06: ATE 0.093 m)"
if [ $NPASS -eq $RUNS ]; then
  echo "[demo] RESULT: PASS ($NPASS/$RUNS runs with ATE RMSE < ${ATE_MAX} m)"; exit 0
else
  echo "[demo] RESULT: FAIL (0/$RUNS runs with ATE RMSE < ${ATE_MAX} m)"; exit 1
fi
