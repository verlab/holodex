#!/usr/bin/env bash
# Run every benchmark config on the Orange Pi, one process per config, appending JSON lines to results.jsonl.
# Expects ~/bench_policy/{venv,onnx,bench_policy.py}. Leaves the gicp tmux session alone; records its load around
# the run. Usage (on the Pi):  cd ~/bench_policy && nohup ./run_bench.sh > run.log 2>&1 &
set -u
cd "$(dirname "$0")"
PY=./venv/bin/python
OUT=results.jsonl
STEPS=${STEPS:-2000}
BIG=${BIG:-7}        # an A76 core (cpu_capacity 1024 on the Orange Pi 4 Pro); LITTLE = an A55
LITTLE=${LITTLE:-2}

snap() {  # system state: load, the gicp pipeline's processes and their CPU
  echo "== $1 $(date +%T) load: $(cut -d' ' -f1-3 /proc/loadavg)"
  ps -eo pid,psr,pcpu,rss,comm --sort=-pcpu | head -8
}

run() { "$@" --steps "$STEPS" >> "$OUT" || echo "FAILED: $*"; }

snap before
for th in 1 4; do
  for m in student6_mlp_gicp student6_tf_gicp student6_tf_gicp_h32 student7_tf_gicp_v2 student6_tfd; do
    run $PY bench_policy.py --model onnx/$m --threads $th
  done
  run $PY bench_policy.py --model onnx/student6_gru_gicp --graph gru_step --threads $th
  run $PY bench_policy.py --model onnx/student6_gru_gicp --graph policy --threads $th --tag window
done
snap middle
# 4 threads without spin-waiting (CPU% vs latency); pinning to one big / one little core at 1 thread
for m in student7_tf_gicp_v2 student6_tfd; do
  run $PY bench_policy.py --model onnx/$m --threads 4 --no-spin --tag nospin
  run taskset -c $BIG $PY bench_policy.py --model onnx/$m --threads 1 --tag pin_a76
  run taskset -c $LITTLE $PY bench_policy.py --model onnx/$m --threads 1 --tag pin_a55
done
snap after
echo DONE
