#!/bin/bash
# Headless benchmark on one NTU VIRAL sequence (ROS 2 bag produced by fetch_ntu.sh):
#   run_demo.sh <seq=eee_01> <replay rate=1> <methods=superlio,fastlio>
# For each method: start the node, record its odometry to TUM, sample its RSS every 0.5 s,
# replay the bag, stop the node (SIGINT -> Super-LIO prints its per-module timing), then
# compute ATE RMSE vs. the Leica ground truth. Prints "[demo] RESULT: PASS|FAIL".
set -u
SEQ=${1:-eee_01}; RATE=${2:-1}; METHODS=${3:-superlio,fastlio}
DATA=${DATA_DIR:-/data}; BAG=$DATA/$SEQ/${SEQ}_ros2; GT=$DATA/$SEQ/ground_truth.csv
OUT=$DATA/results/$SEQ; mkdir -p "$OUT"
DK=/superlio/docker
if [ ! -d "$BAG" ]; then
  echo "[demo] $BAG not found: run  /superlio/docker/fetch_ntu.sh $SEQ  first (mount a volume on /data)"
  echo "[demo] RESULT: FAIL"; exit 1
fi
echo "[demo] host load: $(cat /proc/loadavg) | nproc $(nproc) | ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
SUMMARY=$OUT/summary.txt; : > "$SUMMARY"
pass=1

run_method() {
  local M=$1 EXE ARGS TOPIC
  case $M in
    superlio) EXE="ros2 run super_lio super_lio_node --ros-args --params-file /ws/install/super_lio/share/super_lio/config/NTU.yaml"; TOPIC=/lio/odom ;;
    fastlio)  EXE="ros2 run fast_lio fastlio_mapping --ros-args --params-file $DK/fastlio_ntu.yaml"; TOPIC=/Odometry ;;
    *) echo "unknown method $M"; return 1 ;;
  esac
  local LOG=$OUT/${M}.log TUM=$OUT/${M}_tum.txt MEM=$OUT/${M}_mem.txt
  echo "[demo] ===== $M on $SEQ (rate ${RATE}x) ====="
  python3 $DK/record_odom.py $TOPIC "$TUM" > "$OUT/${M}_rec.log" 2>&1 & local REC=$!
  (cd "$OUT" && exec $EXE) > "$LOG" 2>&1 & local NODE=$!
  sleep 4
  local PID; PID=$(pgrep -f -n "lib/(super_lio/super_lio_node|fast_lio/fastlio_mapping)")
  ( : > "$MEM"; while kill -0 "$PID" 2>/dev/null; do
      awk -v t="$(date +%s.%N)" '/VmRSS/{print t, $2}' /proc/$PID/status >> "$MEM" 2>/dev/null; sleep 0.5; done ) & local MON=$!
  local t0; t0=$(date +%s.%N)
  ros2 bag play "$BAG" --rate "$RATE" > "$OUT/${M}_play.log" 2>&1
  local t1; t1=$(date +%s.%N)
  sleep 3
  kill -INT "$PID" 2>/dev/null; sleep 3
  kill -INT $NODE 2>/dev/null; wait $NODE 2>/dev/null
  kill $MON 2>/dev/null; kill -INT $REC 2>/dev/null; wait $REC 2>/dev/null
  local peak; peak=$(awk 'BEGIN{m=0}{if($2>m)m=$2}END{printf "%.1f", m/1024}' "$MEM")
  echo "[demo] $M: replay wall time $(awk -v a=$t0 -v b=$t1 "BEGIN{printf \"%.1f\", b-a}") s, peak RSS ${peak} MB, $(wc -l < "$TUM") odometry poses"
  local per=""
  if [ "$M" = superlio ]; then
    grep -a "average time usage" "$LOG" | sed 's/.*> \[/  [/'
    per=$(grep -a "average time usage" "$LOG" | sed -E 's/.*usage: ([0-9.e+-]+) ms.*/\1/' | awk '{s+=$1}END{printf "%.3f", s}')
  else
    # FAST-LIO2 (runtime_pos_log_enable): "ave total" = running mean of the whole per-scan pipeline
    per=$(grep -a "ave total" "$LOG" | tail -1 | sed -E 's/.*ave total: ([0-9.]+).*/\1/' | awk '{printf "%.3f", $1*1000}')
    grep -a "ave total" "$LOG" | tail -1 | sed 's/^/  /'
  fi
  echo "[demo] $M: mean per-scan processing time ${per} ms"
  local ate; ate=$(python3 $DK/eval_ate.py "$TUM" "$GT" 2>&1); echo "$ate" | grep '^\[ate\]'
  local rmse cov; rmse=$(echo "$ate" | awk '/^ATE_RMSE /{print $2}'); cov=$(echo "$ate" | awk '/^COVERAGE/{print $2}')
  echo "$M seq=$SEQ rate=$RATE ate_rmse_m=${rmse:-nan} ate_no_lever_m=$(echo "$ate" | awk '/NOLEVER/{print $2}') coverage=${cov:-0} per_scan_ms=${per:-nan} peak_rss_mb=$peak" | tee -a "$SUMMARY"
  if [ -z "$rmse" ] || awk -v r="$rmse" -v c="${cov:-0}" 'BEGIN{exit !(r>1.0 || c<0.9)}'; then pass=0; fi
}

IFS=, read -ra MS <<< "$METHODS"
for m in "${MS[@]}"; do run_method "$m"; done
echo "[demo] ===== summary ($SEQ) ====="; cat "$SUMMARY"
chown -R --reference="$DATA" "$DATA/results" 2>/dev/null
echo "[demo] host load after run: $(cat /proc/loadavg)"
if [ $pass = 1 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
