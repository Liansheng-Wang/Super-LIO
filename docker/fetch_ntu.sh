#!/bin/bash
# Download NTU VIRAL sequences (official Hugging Face mirror of the NTU Dataverse release,
# no account needed), keep only the topics Super-LIO/FAST-LIO use (horizontal Ouster OS1-16
# + VectorNav IMU) and convert them to a ROS 2 (sqlite3) bag: /data/<seq>/<seq>_ros2.
# Usage: fetch_ntu.sh eee_01 [nya_01 sbs_01 ...]
set -euo pipefail
BASE=https://huggingface.co/datasets/Yuan-Shenghai/NTU-VIRAL-DATASET/resolve/main
OUT=${DATA_DIR:-/data}
for SEQ in "${@:-eee_01}"; do
  D=$OUT/$SEQ; mkdir -p "$D"
  if [ -d "$D/${SEQ}_ros2" ]; then echo "[fetch] $SEQ already converted"; continue; fi
  [ -f "$D/ground_truth.csv" ] || curl -fL --retry 5 -o "$D/ground_truth.csv" "$BASE/ground_truth/$SEQ/ground_truth.csv"
  if [ ! -f "$D/$SEQ.bag" ]; then
    [ -f "$D/$SEQ.zip.done" ] || { curl -fL --retry 5 -C - -o "$D/$SEQ.zip" "$BASE/sequences/$SEQ.zip" && touch "$D/$SEQ.zip.done"; }
    if unzip -l "$D/$SEQ.zip" | grep -q '\.bag$'; then
      unzip -o -j "$D/$SEQ.zip" '*.bag' -d "$D"
    else  # some sequences (e.g. nya_01) are a zip nested in a zip
      unzip -o -j "$D/$SEQ.zip" '*.zip' -d "$D/inner" && unzip -o -j "$D"/inner/*.zip '*.bag' -d "$D" && rm -rf "$D/inner"
    fi
    [ -f "$D/$SEQ.bag" ] || mv "$D"/*.bag "$D/$SEQ.bag"
  fi
  rosbags-convert --src "$D/$SEQ.bag" --dst "$D/${SEQ}_ros2" \
      --include-topic /os1_cloud_node1/points --include-topic /imu/imu
  echo "[fetch] $SEQ -> $D/${SEQ}_ros2"
  [ "${KEEP_RAW:-0}" = 1 ] || rm -f "$D/$SEQ.zip" "$D/$SEQ.zip.done" "$D/$SEQ.bag"
done
