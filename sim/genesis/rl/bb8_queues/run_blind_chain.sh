#!/bin/bash
cd /draft-nvme/alls/adapt
while tmux has-session -t =blindsmk 2>/dev/null || tmux has-session -t =n1230b 2>/dev/null; do sleep 5; done
grep -q BLINDDONE runs/smoke_blind/r_101.txt || { echo "SMOKE FAILED"; exit 1; }
bash run_blind.sh 101; bash run_blind.sh 102; echo BLINDALLDONE
