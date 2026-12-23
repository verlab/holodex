#!/bin/bash
# 2026-12-23 (code sim/genesis/rl_v10), evaluation only: the lab condition (gyro scale 0.997-1.003) for the Kalman variants.
# *_cal_*   = lab blocks A, B, G, C, D for kf2 alone, same draws and arguments as runs/gyrocal (kf4 and the students are there).
# var_cal_* = varied courses, good and slippery floors: does s23 still cover both ranges when the gyro is calibrated?
# table_cal_* = robot course: does rhi/m2 still beat kf4 when the gyro is calibrated? usage: run_kfcal.sh [smoke]
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
R=runs/kfcal; NE=2048; PER=80; S="51 52 53"; SV="61 62"; L=3; C=runs/classical; V=runs/rhi; G="gicp_v2 gicp_v3"
FL=clean,rr0.0005,rr0.001,rr0.002,rr0.003,rr0.004,rr0.005; LV=clean,nominal,mid_slip,patch,push; LT=clean,nominal,mid_slip,patch,push,yaw_scale,moving_obj
[ "$1" = smoke ] && { R=runs/smoke_kfcal; NE=128; PER=4; S=51; SV=61; L=1; G=gicp_v3; FL=rr0.004; LV=nominal; LT=nominal; }
mkdir -p $R
say() { echo "[$(date "+%F %T")] $*"; }
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v10"
rr() { o=$1; shift; grep -q REALREPLAYDONE $R/$o.txt 2>/dev/null && return; $D/real_replay.py --kf $C/kf2.pt --robot-only --delays 3,4 --per $PER --out $R/$o.pt "$@" --env motor_kv=40 roller_rolling_friction=5e-4,5e-4 gyro_scale=0.997,1.003 2>&1 | grep --line-buffered -E "^SIM|^EFF|DONE|Error|File|assert" > $R/$o.txt; say "$o $(tail -1 $R/$o.txt | cut -c1-80)"; }
ev() { o=$1; shift; grep -q ODOMSTRESS2DONE $R/$o.txt 2>/dev/null && return; mkdir -p $R/$o; $D/odom_stress.py --policies-only --n-envs $NE --teacher runs/teacher10/model_01800.pt --out $R/$o/r.pt "$@" \
  --env robot_chain=1 motor_kv=40 imu_age=0.005,0.015 motor_delay=3,4 roller_rolling_friction=5e-4,5e-4 imu_batch_p=0 gyro_scale=0.997,1.003 2>&1 | grep --line-buffered -E "RES|PATH|OSC|Error|File|Traceback|DONE" > $R/$o.txt; say "$o $(tail -1 $R/$o.txt | cut -c1-80)"; }
say start
for s in $S; do
  rr B_floor_cal_$s --seed $s --laps 1 --rest 4 --imu fresh --levels $FL
  rr C_bias_cal_$s --seed $s --laps 1 --rest 4 --imu fresh --levels rr0.0005 --odom obj_v=0.05
  for g in $G; do rr G_${g}_cal_$s --seed $s --laps 1 --rest 4 --imu fresh --levels clean,rr0.0005 --gicp $g; done
  rr D_load_cal_$s --seed $s --laps 1 --rest 4 --imu fresh --levels side_load,soap
  rr A_delay_cal_$s --seed $s --laps $L --levels clean,rr0.0005
done
for s in $SV; do
  ev var_cal_$s --seed-base $s --levels $LV --policy kf4:ctl@$C/kf4.pt --policy kf2:ctl@$C/kf2.pt --policy s23:runs/s23/last.pt --policy s25:runs/s25/last.pt
  ev table_cal_$s --seed-base $s --scen lab_square,lab_spin --levels $LT --policy kf4:ctl@$C/kf4.pt --policy m2:ctl@$V/m2.pt --policy rhi:ctl@$V/rhi.pt --policy kf2:ctl@$C/kf2.pt --policy s23:runs/s23/last.pt
done
echo KFCALDONE
