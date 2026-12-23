#!/bin/bash
# 2026-12-23 (code sim/genesis/rl_v12 = rl_v11 + tuner seed fix + floor calibration in odom_stress + axes in why_floor). Improve the
# Kalman: criteria in docs/rl_experiments.md 2026-12-23 (noite).  usage: run_kfbest.sh cal|tune0|tune1|front|smoke
# cal: per-axis check of the diagonal, then filters that start from a 9 s floor calibration. tune0/tune1: five floor ranges, two
# searches (seed 0 from kf2, seed 1 from kf4), one process each. front: the ten filters, after both tunes.
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
R=runs/kfbest; C=runs/classical; W=runs/whys23; mkdir -p $R
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v12"
E="robot_chain=1 motor_kv=40 imu_age=0.005,0.015 motor_delay=3,4 roller_rolling_friction=5e-4,5e-4 imu_batch_p=0 gyro_scale=0.997,1.003"
LV=clean,nominal,fl1,mid_slip,fl25,fl3,fl4,hi_slip,moving_obj,person,blind
HI="2e-3 2.5e-3 3e-3 4e-3 7e-3"
say() { echo "[$(date "+%F %T")] $*"; }
ev() { o=$R/$1; n=$2; s=$3; l=$4; shift 4; mkdir -p $o; grep -q ODOMSTRESS2DONE $o.txt 2>/dev/null || $D/odom_stress.py --policies-only --batch --n-envs $n --out $o/r.pt --seed-base $s --levels $l "$@" --env $E 2>&1 | grep --line-buffered -E "RES|PATH|OSC|CAL|Error|File|Traceback|DONE" > $o.txt; say "$o $(tail -1 $o.txt | cut -c1-90)"; }
CALP="--policy kf4:ctl@$C/kf4.pt --policy kf4c:ctl@$C/kf4.pt+cal --policy kf4c5:ctl@$C/kf4.pt+cal5e-4 --policy kf4c20:ctl@$C/kf4.pt+cal2e-3 --policy kf2:ctl@$C/kf2.pt --policy kf2c:ctl@$C/kf2.pt+cal --policy kfwc:ctl@$W/kfw.pt+cal"
tune() { i=$C/kf2.pt; [ $1 = 1 ] && i=$C/kf4.pt
  for h in $HI; do o=$R/kf_${h}_s$1; [ -f $o.pt ] || $D/classical.py --kind kf --init $i --odom-mix-v 4 --rolling 1e-4 $h --seed $1 --env robot_chain=1 motor_kv=40 $TUNE --out $o.pt > $o.txt 2>&1; say "$o $(tail -1 $o.txt | cut -c1-90)"; done; echo TUNE$1DONE; }
case $1 in
smoke) R=runs/smoke_kfbest; mkdir -p $R; ev cal 4608 61 mid_slip $CALP; HI=2e-3; TUNE="--gens 1 --sets 8 --n-envs 1024 --seconds 2"; tune 1;;
cal) o=$R/axes; grep -q WHYDONE $o.txt 2>/dev/null || $D/why_floor.py --n-envs 768 --floors 5e-4,2e-3 --seed 61 --ctl kf4:$C/kf4.pt --ctl kf4+:$C/kf4.pt --ctl kf:$C/kf.pt --env $E --out $o.pt 2>&1 | grep --line-buffered -E "^WHY|^AXES|Error|File|Traceback" > $o.txt; say "$o $(tail -1 $o.txt | cut -c1-80)"
  for s in 61 62; do ev cal_$s 4608 $s $LV $CALP; done; echo CALDONE;;
tune0) tune 0;;
tune1) tune 1;;
front) until grep -q TUNE0DONE kfbest_tune0.log && grep -q TUNE1DONE kfbest_tune1.log; do sleep 30; done
  P="--policy kf4:ctl@$C/kf4.pt --policy kfw:ctl@$W/kfw.pt"; for h in $HI; do for k in 0 1; do P="$P --policy k${h}s$k:ctl@$R/kf_${h}_s$k.pt"; done; done
  for s in 61 62; do ev front_$s 7020 $s $LV $P; done; echo FRONTDONE;;
esac
