#!/bin/bash
# 2026-12-30: run_1230.sh in series (one tune takes 13 of the 16 GB)
cd /draft-nvme/alls/adapt
while tmux has-session -t tune_n_0 2>/dev/null; do sleep 3; done; cat tune1230_n_0.log
SMOKE=1 bash run_1230.sh table 91
grep -q ODOMSTRESS2DONE runs/smoke_n1230/table_91.txt || { echo "SMOKE TABLE FAILED"; }
for x in "tune n 0" "tune n 1" "tune w 0" "tune w 1" "delay 91" "table 91" "table 92" "table 93" "delay 92" "delay 93" "table 94" "table 95" "table 96"; do bash run_1230.sh $x; done
echo N1230DONE
