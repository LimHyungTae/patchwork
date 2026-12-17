#!/bin/bash
# Headless Patchwork demo.
#  1. Bundled Ouster OS1-128 scans (materials/*.pcd) -> upstream run_patchwork.launch.yaml
#     (sensor_type:=ouster128) via docker/scan_player.py; per-scan ground / non-ground counts.
#  2. If DATASET_PATH (default /data/seq) holds velodyne/*.bin + labels/*.label, the upstream
#     SemanticKITTI evaluation (evaluate.launch.yaml, velodyne64 config) and a P/R/F1 summary.
# Env: DATASET_PATH, SEQ (name for the output file, default: basename of DATASET_PATH),
#      MAX_FRAMES (evaluate only the first n scans), MIN_PRECISION / MIN_RECALL (default 85),
#      OUT_DIR (keep outputs there; default: a fresh temporary directory).
set -u
PKG_DIR=/ros2_ws/src/patchwork
DATASET_PATH=${DATASET_PATH:-/data/seq}
SEQ=${SEQ:-$(basename "$DATASET_PATH")}
OUT_DIR=${OUT_DIR:-$(mktemp -d)}
mkdir -p "$OUT_DIR"
status=0

echo "[demo] part 1: bundled Ouster OS1-128 scans"
mkdir -p "$OUT_DIR/pcd_ascii"
pcds=()
for f in "$PKG_DIR"/materials/*.pcd; do
  out="$OUT_DIR/pcd_ascii/$(basename "$f")"
  pcl_convert_pcd_ascii_binary "$f" "$out" 0 > /dev/null 2>&1 || status=1
  pcds+=("$out")
done
ros2 launch patchwork run_patchwork.launch.yaml start_rviz:=false scan_topic:=/demo/points \
    sensor_type:=ouster128 verbose:=true > "$OUT_DIR/node_online.log" 2>&1 &
launch_pid=$!
python3 "$PKG_DIR/docker/scan_player.py" "${pcds[@]}" || status=1
# SIGINT is ignored by background jobs of a non-interactive shell; ros2 launch handles SIGTERM
kill -TERM "$launch_pid" 2> /dev/null
wait "$launch_pid" 2> /dev/null
grep -E "Time: .* ms" "$OUT_DIR/node_online.log" | sed 's/^/[node] /'

if [ -d "$DATASET_PATH/velodyne" ] && [ -d "$DATASET_PATH/labels" ]; then
  echo "[demo] part 2: SemanticKITTI evaluation on $DATASET_PATH (seq name $SEQ)"
  eval_dir="$OUT_DIR/data/$SEQ"
  mkdir -p "$eval_dir/velodyne" "$eval_dir/labels"
  n=0
  for f in "$DATASET_PATH"/velodyne/*.bin; do
    if [ -n "${MAX_FRAMES:-}" ] && [ "$n" -ge "$MAX_FRAMES" ]; then break; fi
    b=$(basename "$f" .bin)
    ln -s "$f" "$eval_dir/velodyne/$b.bin"
    ln -s "$DATASET_PATH/labels/$b.label" "$eval_dir/labels/$b.label"
    n=$((n + 1))
  done
  rm -f "$OUT_DIR/patchwork/$SEQ.txt"
  HOME="$OUT_DIR" ros2 launch patchwork evaluate.launch.yaml start_rviz:=false \
      evaluate_semantickitti:=true dataset_path:="$eval_dir" > "$OUT_DIR/node_eval.log" 2>&1
  grep -E "Total .* files|: \[0\] Precision|Finished" "$OUT_DIR/node_eval.log" | sed 's/^/[node] /'
  if [ -s "$OUT_DIR/patchwork/$SEQ.txt" ]; then
    python3 "$PKG_DIR/docker/summarize_eval.py" "$OUT_DIR/patchwork/$SEQ.txt" \
        "${MIN_PRECISION:-85}" "${MIN_RECALL:-85}" || status=1
  else
    echo "[demo] no evaluation output (see $OUT_DIR/node_eval.log)"
    status=1
  fi
else
  echo "[demo] part 2 skipped: mount a SemanticKITTI sequence at $DATASET_PATH to run the evaluation"
fi

echo "[demo] outputs in $OUT_DIR"
if [ "$status" -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit "$status"
