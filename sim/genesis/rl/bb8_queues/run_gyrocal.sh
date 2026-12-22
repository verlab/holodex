#!/bin/bash
# 2026-12-21 (code sim/genesis/rl_v10): paper1, lab1 and lab2 again with another gyro scale; same draws and arguments otherwise.
# Evaluation only, nothing is tuned or trained again. Starts after PAPER1DONE. usage: run_gyrocal.sh [smoke]
#   cal  = 0.997-1.003, a robot whose scale was calibrated (training range and the other queues: 0.98-1.02)
#   meas = 0.983-0.991, the robot as measured on 15 and 18/12 with no correction (gyro -1.4..-1.7%, quaternion -0.9..-1.0%;
#          the simulator has one scale for both). Lab predictions only.
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
R=runs/gyrocal; NE=2048; PER=80; S="51 52 53"; SM="51 52"; L=3; C=runs/classical; G="gicp_v2 gicp_v3"
LV=clean,nominal,mid_slip,patch,push,blind,spin_silent,yaw_scale,person,moving_obj; FL=clean,rr0.0005,rr0.001,rr0.002,rr0.003,rr0.004,rr0.005
PID=$C/pid4.pt
[ "$1" = smoke ] && { R=runs/smoke_gyrocal; NE=128; PER=4; S=51; SM=51; L=1; G=gicp_v3; LV=nominal; FL=rr0.004; PID=runs/smoke_paper1/pid4.pt; }
mkdir -p $R
say() { echo "[$(date "+%F %T")] $*"; }
if [ "$1" != smoke ]; then say waiting; until grep -q PAPER1DONE paper1.log; do tmux has-session -t paper1 2>/dev/null || { sleep 5; grep -q PAPER1DONE paper1.log || say "paper1 ended without PAPER1DONE, going on"; break; }; sleep 30; done; fi
say start
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v10"
for s in $S; do o=$R/table_cal_$s; grep -q ODOMSTRESS2DONE $o.txt 2>/dev/null && continue; mkdir -p $o
  $D/odom_stress.py --policies-only --n-envs $NE --teacher runs/teacher10/model_01800.pt --out $o/r.pt --seed-base $s --scen lab_square,lab_spin --levels $LV \
    --policy pid4:ctl@$PID --policy kf4:ctl@$C/kf4.pt --policy s23:runs/s23/last.pt --policy s25:runs/s25/last.pt --policy s28:runs/s28/last.pt --policy akf1:ctl@runs/akf1.pt \
    --env robot_chain=1 motor_kv=40 imu_age=0.005,0.015 motor_delay=3,4 roller_rolling_friction=5e-4,5e-4 imu_batch_p=0 gyro_scale=0.997,1.003 2>&1 | grep --line-buffered -E "RES|PATH|OSC|Error|File|Traceback|DONE" > $o.txt
  say "table_cal_$s $(tail -1 $o.txt | cut -c1-80)"; done
P="--kf $C/kf4.pt --student s23:runs/s23/last.pt --student s24:runs/s24/last.pt --student s25:runs/s25/last.pt --robot-only --delays 3,4 --per $PER"
rr() { o=$1; shift; grep -q REALREPLAYDONE $R/$o.txt 2>/dev/null && return; $D/real_replay.py $P --out $R/$o.pt "$@" --env motor_kv=40 roller_rolling_friction=5e-4,5e-4 gyro_scale=$GS 2>&1 | grep --line-buffered -E "^SIM|^EFF|DONE|Error|File|assert" > $R/$o.txt; say "$o $(tail -1 $R/$o.txt | cut -c1-80)"; }
lab() { t=$1; GS=$2; s=$3
  [ $R = runs/smoke_gyrocal ] || rr A_delay_${t}_$s --seed $s --laps $L --levels clean,rr0.0005
  rr B_floor_${t}_$s --seed $s --laps 1 --rest 4 --imu fresh --levels $FL
  for g in $G; do rr G_${g}_${t}_$s --seed $s --laps 1 --rest 4 --imu fresh --levels clean,rr0.0005 --gicp $g; done
  [ $R = runs/smoke_gyrocal ] && return
  rr C_bias_${t}_$s --seed $s --laps 1 --rest 4 --imu fresh --levels rr0.0005 --odom obj_v=0.05
  rr D_load_${t}_$s --seed $s --laps 1 --rest 4 --imu fresh --levels side_load,soap; }
for s in $S; do lab cal 0.997,1.003 $s; done
for s in $SM; do lab meas 0.983,0.991 $s; done
echo GYROCALDONE
