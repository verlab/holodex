#!/bin/bash
# 2026-12-21 (code sim/genesis/rl_v10): predictions for block G of docs/protocolo_lab.md (GICP in the loop), evaluation only.
# Starts by itself after LAB1DONE. gicp_v2 = usual faults, gicp_v3 = + silent losses in turns. usage: run_lab2.sh [smoke]
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
R=runs/lab2; PER=80; S="51 52"; G="gicp_v2 gicp_v3"; LV=clean,rr0.0005
[ "$1" = smoke ] && { R=runs/smoke_lab2; PER=4; S=51; G=gicp_v3; LV=clean; }
mkdir -p $R
say() { echo "[$(date "+%F %T")] $*"; }
if [ "$1" != smoke ]; then say waiting; until grep -q LAB1DONE lab1.log; do tmux has-session -t lab1 2>/dev/null || { sleep 5; grep -q LAB1DONE lab1.log || say "lab1 ended without LAB1DONE, going on"; break; }; sleep 30; done; fi
say start
for s in $S; do for g in $G; do o=G_${g}_$s; grep -q REALREPLAYDONE $R/$o.txt 2>/dev/null && continue
  docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v10/real_replay.py \
    --kf runs/classical/kf4.pt --student s23:runs/s23/last.pt --student s24:runs/s24/last.pt --student s25:runs/s25/last.pt --robot-only --delays 3,4 --imu fresh --per $PER \
    --seed $s --laps 1 --rest 4 --levels $LV --gicp $g --out $R/$o.pt --env motor_kv=40 roller_rolling_friction=5e-4,5e-4 2>&1 | grep --line-buffered -E "^SIM|^EFF|DONE|Error|File|assert" > $R/$o.txt
  say "$o $(tail -1 $R/$o.txt | cut -c1-80)"; done; done
echo LAB2DONE
