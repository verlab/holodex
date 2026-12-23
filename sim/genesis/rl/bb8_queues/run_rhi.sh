#!/bin/bash
# 2026-12-22 (code sim/genesis/rl_v10), evaluation only: is kf4 really the best tuning of this filter? kf4 with every measurement
# noise x4 and process noise x1/4 (rhi) beat it on the lab course (night24). m2 = x2, x1/2; m8 = x8, x1/8.
# var_* = 9 varied courses, lab_* = robot course; draws not used before (61, 62). floor_* = lab block B for kf2 (tuned on the wide
# floor range 1e-4..7e-3, as s23 and s25 were trained; kf4 only saw up to 2e-3) and for rhi. usage: run_rhi.sh [smoke]
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
R=runs/rhi; NE=2048; PER=80; S="61 62"; C=runs/classical; FL=clean,rr0.0005,rr0.001,rr0.002,rr0.003,rr0.004,rr0.005
LV=clean,nominal,mid_slip,patch,push,blind,spin_silent,yaw_scale,person,moving_obj; LV2=$LV,all_bad
[ "$1" = smoke ] && { R=runs/smoke_rhi; NE=256; PER=4; S=61; LV=nominal; LV2=nominal; FL=rr0.004; }
mkdir -p $R
say() { echo "[$(date "+%F %T")] $*"; }
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v10"
det() { [ -f $R/$1.pt ] || $D/hybrid_kf.py detune $C/kf4.pt $R/$1.pt --r $2 --q $3 | tail -1; }
ev() { out=$1; shift; grep -q ODOMSTRESS2DONE $R/$out.txt 2>/dev/null && return; mkdir -p $R/$out; $D/odom_stress.py --policies-only --n-envs $NE --teacher runs/teacher10/model_01800.pt --out $R/$out/r.pt "$@" 2>&1 | grep --line-buffered -E "RES|PATH|OSC|Error|File|Traceback|DONE" > $R/$out.txt; say "$out $(tail -1 $R/$out.txt | cut -c1-80)"; }
say start
det m2 2 0.5; det rhi 4 0.25; det m8 8 0.125
POL="--policy kf4:ctl@$C/kf4.pt --policy m2:ctl@$R/m2.pt --policy rhi:ctl@$R/rhi.pt --policy m8:ctl@$R/m8.pt --policy kf2:ctl@$C/kf2.pt --policy s23:runs/s23/last.pt"
B="--env robot_chain=1 motor_kv=40 imu_age=0.005,0.015 motor_delay=3,4 roller_rolling_friction=5e-4,5e-4 imu_batch_p=0"
fl() { o=floor_$1_$3; grep -q REALREPLAYDONE $R/$o.txt 2>/dev/null && return; $D/real_replay.py --kf $2 --robot-only --delays 3,4 --per $PER --out $R/$o.pt --seed $3 --laps 1 --rest 4 --imu fresh --levels $FL --env motor_kv=40 roller_rolling_friction=5e-4,5e-4 2>&1 | grep --line-buffered -E "^SIM|^EFF|DONE|Error|File|assert" > $R/$o.txt; say "$o $(tail -1 $R/$o.txt | cut -c1-80)"; }
for s in 51 52; do fl kf2 $C/kf2.pt $s; fl rhi $R/rhi.pt $s; done   # 51, 52: same draws as runs/lab1/B_floor_*
for s in $S; do ev lab_$s --seed-base $s --scen lab_square,lab_spin --levels $LV $POL $B; done
for s in $S; do ev var_$s --seed-base $s --levels $LV2 $POL $B; done
echo RHIDONE
