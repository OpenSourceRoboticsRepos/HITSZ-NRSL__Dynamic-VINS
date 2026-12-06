#!/usr/bin/env bash
# Download a TUM RGB-D fr3 dynamic sequence (rosbag + ground truth) into $1 (default /data).
# Public data, no registration: https://cvg.cit.tum.de/data/datasets/rgbd-dataset
#   walking_xyz 579 MB, walking_static 515 MB, walking_rpy 583 MB, walking_halfsphere 698 MB
set -euo pipefail
DIR="${1:-/data}"; SEQ="${2:-${DEMO_SEQ:-walking_xyz}}"
BASE=https://cvg.cit.tum.de/rgbd/dataset/freiburg3
mkdir -p "$DIR"
BAG="$DIR/rgbd_dataset_freiburg3_${SEQ}.bag"
GT="$DIR/${SEQ}-groundtruth.txt"
[ -s "$GT" ] || curl -fsSL -o "$GT" "$BASE/rgbd_dataset_freiburg3_${SEQ}-groundtruth.txt"
if [ ! -s "$BAG" ] || [ "$(stat -c %s "$BAG")" -lt 100000000 ]; then
  echo "[fetch] downloading $BAG"
  curl -fL -C - -o "$BAG" "$BASE/rgbd_dataset_freiburg3_${SEQ}.bag"
fi
ls -la "$BAG" "$GT"
