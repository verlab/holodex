#!/bin/bash
# 2026-12-30: the delay run of draw 91, which did not fit in memory in run_1230_chain.sh; after that queue
cd /draft-nvme/alls/adapt
while tmux has-session -t =n1230 2>/dev/null; do sleep 5; done   # "=": exact name, or it matches this very session
bash run_1230.sh delay 91
echo N1230BDONE
