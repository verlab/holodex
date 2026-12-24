#!/bin/bash
# 2026-12-24 (code sim/genesis/rl_v13 = rl_v12 + floor_cal.py). Last round on the Kalman: corrected floor calibration and filters
# tuned to start from it. Criteria in docs/rl_experiments.md 2026-12-24 (noite).  usage: run_kfcal2.sh smoke|all
# vars: variants of the maneuver against the true efficiency, picks one. tune: two floor ranges x two searches. eval: draws 63/64.
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
R=runs/kfcal2; C=runs/classical; W=runs/whys23
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v13"
E="robot_chain=1 motor_kv=40 imu_age=0.005,0.015 motor_delay=3,4 roller_rolling_friction=5e-4,5e-4 imu_batch_p=0 gyro_scale=0.997,1.003"
LV=clean,nominal,fl1,mid_slip,fl25,fl4,hi_slip,moving_obj,person,blind
HI="2.5e-3 4e-3"; NV=2048; FL=5e-4,2e-3; SD=71,72; NE=8064; SEEDS="63 64"; TUNE=
say() { echo "[$(date "+%F %T")] $*"; }
[ $1 = smoke ] && { R=runs/smoke_kfcal2; HI=4e-3; NV=256; FL=2e-3; SD=71; NE=1152; LV=mid_slip,moving_obj; SEEDS=61; TUNE="--gens 1 --sets 8 --n-envs 1024 --seconds 2"; }
mkdir -p $R
o=$R/vars; grep -q FLOORCALDONE $o.txt 2>/dev/null || $D/floor_cal.py --ctl $C/kf4.pt --n-envs $NV --floors $FL --seeds $SD --env $E --out $o.pt 2>&1 | grep --line-buffered -E "^VAR|^WORST|^BEST|DONE|Error|File|Traceback" > $o.txt
SPEC=$(awk '/^BEST/{print $3}' $o.txt); say "vars done, spec $SPEC"; [ -z "$SPEC" ] && { echo "Error: no spec"; exit 1; }
P="--policy kf4:ctl@$C/kf4.pt --policy kf4c:ctl@$C/kf4.pt+cal --policy kfwc:ctl@$W/kfw.pt+cal"
for k in 1 0; do i=$C/kf2.pt; [ $k = 1 ] && i=$C/kf4.pt
  for h in $HI; do o=$R/kfc_${h}_s$k
    [ -f $o.pt ] || $D/classical.py --kind kf --init $i --odom-mix-v 4 --rolling 1e-4 $h --seed $k --cal $SPEC --cal-ctl $C/kf4.pt --env robot_chain=1 motor_kv=40 $TUNE --out $o.pt > $o.txt 2>&1
    say "$o $(tail -1 $o.txt | cut -c1-90)"; P="$P --policy t${h}s$k:ctl@$o.pt+cal"; done; done
for s in $SEEDS; do o=$R/ev_$s; mkdir -p $o
  grep -q ODOMSTRESS2DONE $o.txt 2>/dev/null || $D/odom_stress.py --policies-only --batch --n-envs $NE --out $o/r.pt --seed-base $s --levels $LV --cal-spec $SPEC $P --env $E 2>&1 | grep --line-buffered -E "RES|PATH|OSC|CAL|Error|File|Traceback|DONE" > $o.txt
  say "$o $(tail -1 $o.txt | cut -c1-90)"; done
echo KFCAL2DONE
