#!/usr/bin/env bash
# Headless Dynamic-VINS demo on a TUM RGB-D fr3 dynamic sequence (VO mode, as in Table I).
#  1. fetch the TUM bag + ground truth into $DEMO_DATA if missing (public, ~0.6 GB)
#  2. run the authors' yolo_ros YOLOv5s on CPU over every RGB frame -> detections bag
#     (cached in $DEMO_DATA), reporting the detector frame rate
#  3. roscore (port $ROS_MASTER_PORT) + EstimatorNodelet with config/tum_rgbd/tum_fr3.yaml
#     (only output_path / num_threads changed), rosbag play RGB + depth + /untracked_info
#  4. same with empty detections (ablation "W/O object detection") if DEMO_ABLATION=1
#  5. ATE RMSE vs ground truth; PASS if the run with detections tracks >= 90 % of the
#     sequence with ATE RMSE < 0.10 m (paper: 0.0486 m on walking_xyz)
set -u
source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash
D=/catkin_ws/src/Dynamic-VINS/docker
DATA="${DEMO_DATA:-/data}"; SEQ="${DEMO_SEQ:-walking_xyz}"; RATE="${DEMO_RATE:-0.5}"
THREADS="${DEMO_THREADS:-3}"; ABL="${DEMO_ABLATION:-1}"
PORT="${ROS_MASTER_PORT:-11512}"
export ROS_MASTER_URI=http://localhost:$PORT ROS_HOSTNAME=localhost OMP_NUM_THREADS=$THREADS
OUT=/tmp/dvins; mkdir -p $OUT
BAG="$DATA/rgbd_dataset_freiburg3_${SEQ}.bag"; GT="$DATA/${SEQ}-groundtruth.txt"
echo "[demo] host load: $(cat /proc/loadavg)"

$D/fetch_tum.sh "$DATA" "$SEQ" || { echo "[demo] RESULT: FAIL (no data)"; exit 1; }

DET="$DATA/${SEQ}_yolov5s_dets.bag"
if [ ! -s "$DET" ] || [ "${DEMO_REDETECT:-0}" = 1 ]; then
  echo "[demo] YOLOv5s (authors' yolo_ros, CPU, $THREADS threads) over all frames..."
  python3 $D/precompute_detections.py "$BAG" "$DET.tmp" /camera/rgb/image_color 2>&1 \
    | grep -v -E "^\s*$" | tee $OUT/detect.log && mv "$DET.tmp" "$DET"
else
  echo "[demo] reusing cached detections $DET"
fi
[ -s "$DET" ] || { echo "[demo] RESULT: FAIL (detection step)"; exit 1; }
python3 $D/precompute_detections.py "$BAG" "$OUT/empty_dets.bag" /camera/rgb/image_color --empty | tail -1

roscore -p $PORT > $OUT/roscore.log 2>&1 &
ROSCORE=$!
for i in $(seq 30); do rosparam list >/dev/null 2>&1 && break; sleep 1; done

run_vins () {  # $1 = name, $2 = detections bag
  local name=$1 dets=$2 res=$OUT/$1
  mkdir -p $res
  sed -e "s#^output_path:.*#output_path: \"$res\"#" -e "s#^num_threads:.*#num_threads: $THREADS#" \
      /catkin_ws/src/Dynamic-VINS/config/tum_rgbd/tum_fr3.yaml > $res/config.yaml
  roslaunch $D/demo_tum.launch config_path:=$res/config.yaml > $res/vins.log 2>&1 &
  local LP=$!
  for i in $(seq 60); do grep -q "waiting for image" $res/vins.log && break; sleep 1; done
  sleep 2
  echo "[demo] [$name] rosbag play -r $RATE (RGB, depth, /untracked_info) ..."
  local t0=$(date +%s)
  rosbag play -q -r $RATE "$BAG" "$dets" \
      --topics /camera/rgb/image_color /camera/depth/image /untracked_info > $res/play.log 2>&1
  sleep 5
  kill -INT $LP 2>/dev/null; sleep 5; kill -9 $LP 2>/dev/null; pkill -9 -f nodelet 2>/dev/null
  wait $LP 2>/dev/null
  echo "[demo] [$name] wall time $(( $(date +%s) - t0 )) s; restarts: $(grep -c 'restart the estimator' $res/vins.log)," \
       "failure detections: $(grep -ci 'failure detection' $res/vins.log)"
  grep -E "average|costs" $res/vins.log | tail -2
  local line; line=$(python3 $D/evaluate_ate.py $res/vins_result_no_loop.csv "$GT")
  echo "[demo] ATE [$name] $SEQ: $line"
  echo "$line" > $res/ate.txt
}

run_vins with_yolo "$DET"
[ "$ABL" = 1 ] && run_vins no_detection "$OUT/empty_dets.bag"
kill $ROSCORE 2>/dev/null; wait $ROSCORE 2>/dev/null

declare -A PAPER=([walking_xyz]="0.0486 / 0.0592" [walking_static]="0.0077 / 0.3458"
                  [walking_rpy]="0.0629 / 0.2138" [walking_halfsphere]="0.0608 / 0.0988")
ate=$(sed -n 's/.*ATE_RMSE=\([0-9.]*\).*/\1/p' $OUT/with_yolo/ate.txt)
m=$(sed -n 's/.*matched=\([0-9]*\) span=\([0-9.]*\)s\/\([0-9.]*\)s.*/\2 \3/p' $OUT/with_yolo/ate.txt)
cov=$(echo "$m" | awk '{ if ($2>0) printf "%.2f", $1/$2; else print 0 }')
echo "[demo] summary: seq=$SEQ ATE_RMSE(with YOLO)=${ate:-nan} m coverage=${cov}" \
     "ATE_RMSE(no detection)=$(sed -n 's/.*ATE_RMSE=\([0-9.]*\).*/\1/p' $OUT/no_detection/ate.txt 2>/dev/null)" \
     "| paper Table I / Table II (W/O object detection): ${PAPER[$SEQ]:-?} m"
if [ -n "$ate" ] && awk "BEGIN{exit !($ate < 0.10 && $cov >= 0.9)}"; then
  echo "[demo] RESULT: PASS"; exit 0
else
  echo "[demo] RESULT: FAIL"; exit 1
fi
