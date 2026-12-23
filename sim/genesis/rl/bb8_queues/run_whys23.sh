#!/bin/bash
# 2026-12-23 (code sim/genesis/rl_v11 = rl_v10 + floor levels + why_floor.py), starts after KFCALDONE. Why does s23 do well on good AND
# slippery floors, when each Kalman only does on one? Gyro calibrated (0.997-1.003). Criteria in docs/rl_experiments.md 2026-12-23.
# 1) why_*: error over time, slip estimate, filters told the true slip (kf4+, kf2+), what the network adds
# 2) kfw, kfwb: Kalman tuned on the wide floor range AND with moving objects (two search seeds): the baseline that was missing
# 3) floor_*: six floors and three faults, 9 varied courses, three training seeds of s23.  usage: run_whys23.sh [smoke]
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
R=runs/whys23; NE=2048; NW=2048; S="61 62"; C=runs/classical; FW=5e-4,1e-3,2e-3,4e-3,6e-3; LV=clean,nominal,fl1,mid_slip,fl4,hi_slip,moving_obj,person,blind; TUNE=""; SEC=10
[ "$1" = smoke ] && { R=runs/smoke_whys23; NE=256; NW=64; S=61; FW=2e-3; LV=fl4; TUNE="--gens 1 --sets 8 --n-envs 1024 --seconds 2"; SEC=4; }
mkdir -p $R
say() { echo "[$(date "+%F %T")] $*"; }
if [ "$1" != smoke ]; then say waiting; until grep -q KFCALDONE kfcal.log; do tmux has-session -t kfcal 2>/dev/null || { sleep 5; grep -q KFCALDONE kfcal.log || say "kfcal ended without KFCALDONE, going on"; break; }; sleep 30; done; fi
say start
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v11"
E="robot_chain=1 motor_kv=40 imu_age=0.005,0.015 motor_delay=3,4 roller_rolling_friction=5e-4,5e-4 imu_batch_p=0 gyro_scale=0.997,1.003"
SP="--policy s23:runs/s23/last.pt --policy s23b:runs/s23_seed2/last.pt --policy s23c:runs/s23_seed3/last.pt"
for s in $S; do o=$R/why_$s; grep -q WHYDONE $o.txt 2>/dev/null || $D/why_floor.py --n-envs $NW --seconds $SEC --floors $FW --seed $s --ctl kf4:$C/kf4.pt --ctl kf4+:$C/kf4.pt --ctl kf2:$C/kf2.pt --ctl kf2+:$C/kf2.pt --ctl kf:$C/kf.pt $SP --env $E --out $o.pt 2>&1 | grep --line-buffered -E "^WHY|Error|File|Traceback" > $o.txt; say "$o $(tail -1 $o.txt | cut -c1-80)"; done
t() { o=$R/$1.pt; [ -f $o ] || $D/classical.py --kind kf --init $C/kf2.pt --odom-mix-v 4 --rolling 1e-4 7e-3 --seed $2 --env robot_chain=1 motor_kv=40 $TUNE --out $o > $R/$1.txt 2>&1; say "$1 $(tail -1 $R/$1.txt)"; }
t kfw 0; t kfwb 1
for s in $S; do o=$R/floor_$s; mkdir -p $o; grep -q ODOMSTRESS2DONE $o.txt 2>/dev/null || $D/odom_stress.py --policies-only --n-envs $NE --teacher runs/teacher10/model_01800.pt --out $o/r.pt --seed-base $s --levels $LV \
  --policy kf4:ctl@$C/kf4.pt --policy kf2:ctl@$C/kf2.pt --policy kfw:ctl@$R/kfw.pt --policy kfwb:ctl@$R/kfwb.pt $SP --policy s25:runs/s25/last.pt --env $E 2>&1 | grep --line-buffered -E "RES|PATH|OSC|Error|File|Traceback|DONE" > $o.txt; say "$o $(tail -1 $o.txt | cut -c1-80)"; done
echo WHYS23DONE
