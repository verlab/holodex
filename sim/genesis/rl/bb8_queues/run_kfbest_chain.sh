#!/bin/bash
# kfbest, one GPU job at a time (a search with 8192 robots needs most of the 16 GB): cal (already running) -> tune1 -> tune0 -> front
cd /draft-nvme/alls/adapt
until grep -q CALDONE kfbest_cal.log; do tmux has-session -t kfcalx 2>/dev/null || { sleep 5; grep -q CALDONE kfbest_cal.log || echo "cal ended without CALDONE, going on"; break; }; sleep 10; done
while tmux has-session -t kfsmoke 2>/dev/null; do sleep 10; done
bash run_kfbest.sh tune1 > kfbest_tune1.log 2>&1
bash run_kfbest.sh tune0 > kfbest_tune0.log 2>&1
bash run_kfbest.sh front > kfbest_front.log 2>&1
echo KFBESTDONE
