#!/bin/bash
# 2026-12-28: starts the remaining parts of run_whyteacher.sh and run_resf_g.sh one by one, only while the GPU has 6 GB free (one part uses 3-4 GB).
cd /draft-nvme/alls/adapt
gate() { sleep 40; until [ "$(nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits)" -gt 6000 ]; do sleep 5; done; }
for u in 71:d34 72:d34 71:own 71:d0 71:d2 72:d2 71:d1 72:d1 71:d6 72:d6; do gate
  SEEDS=${u%:*} CONDS=${u#*:} bash run_whyteacher.sh > wt_${u/:/_}.log 2>&1 & done
while tmux ls | grep -q "^rg5"; do sleep 5; done
for s in 51 52 53; do gate; SEEDS=$s bash run_resf_g.sh > rgb$s.log 2>&1 & done
wait; while tmux has-session -t wt3 2>/dev/null; do sleep 5; done
echo POOL1228DONE
