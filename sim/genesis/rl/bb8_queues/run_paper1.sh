#!/bin/bash
# 2026-12-21 (code sim/genesis/rl_v10): the paper's main table in ONE evaluation: every controller on the same draws, so that no row
# mixes runs. ik and teacher come in by themselves. pid4, kf (kf4), s23, s25 (the two students that go to the robot), s28 (same faults
# as kf4 in training), akf1. Evaluation only. Starts after LAB2DONE. usage: run_paper1.sh [smoke]
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
R=runs/paper1; NE=2048; C=runs/classical; S="51 52 53"; LV=clean,nominal,mid_slip,patch,push,blind,spin_silent,yaw_scale,person,moving_obj
[ "$1" = smoke ] && { R=runs/smoke_paper1; NE=128; S=51; LV=nominal; }
mkdir -p $R
say() { echo "[$(date "+%F %T")] $*"; }
if [ "$1" != smoke ]; then say waiting; until grep -q LAB2DONE lab2.log; do tmux has-session -t lab2 2>/dev/null || { sleep 5; grep -q LAB2DONE lab2.log || say "lab2 ended without LAB2DONE, going on"; break; }; sleep 30; done; fi
say start
# pid4: the PID tuned with the same faults as kf4 (pid3 never saw moving objects, so comparing it with kf4 was unfair)
D="docker run --rm --gpus all -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v10"
P=$C/pid4.pt; TUNE=""; [ "$1" = smoke ] && { P=$R/pid4.pt; TUNE="--gens 1 --sets 8 --n-envs 1024 --seconds 2"; }
[ -f $P ] || $D/classical.py --kind pid --init $C/pid3.pt --odom-mix-v 4 --rolling 1e-4 2e-3 --env robot_chain=1 motor_kv=40 $TUNE --out $P > ${P%.pt}.txt 2>&1; say "pid4 $(tail -1 ${P%.pt}.txt | cut -c1-120)"
for s in $S; do grep -q ODOMSTRESS2DONE $R/lab_$s.txt 2>/dev/null && continue; mkdir -p $R/lab_$s
  docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v10/odom_stress.py \
    --policies-only --n-envs $NE --teacher runs/teacher10/model_01800.pt --out $R/lab_$s/r.pt --seed-base $s --scen lab_square,lab_spin --levels $LV \
    --policy pid4:ctl@$P --policy kf4:ctl@$C/kf4.pt --policy s23:runs/s23/last.pt --policy s25:runs/s25/last.pt --policy s28:runs/s28/last.pt --policy akf1:ctl@runs/akf1.pt \
    --env robot_chain=1 motor_kv=40 imu_age=0.005,0.015 motor_delay=3,4 roller_rolling_friction=5e-4,5e-4 imu_batch_p=0 2>&1 | grep --line-buffered -E "RES|PATH|OSC|Error|File|Traceback|DONE" > $R/lab_$s.txt
  say "lab_$s $(tail -1 $R/lab_$s.txt | cut -c1-80)"; done
echo PAPER1DONE
