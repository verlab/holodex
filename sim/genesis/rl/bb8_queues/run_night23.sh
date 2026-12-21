# 2026-12-20 (code sim/genesis/rl_v7), starts by itself after NIGHT22DONE: hybrid Kalman (kf4 + network scaling its noises,
# hybrid_kf.py) x2 training seeds, then the same evaluation as night22 against kf4 and s23. usage: run_night23.sh [smoke]
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
R=runs; NE=2048; C=runs/classical; AN=4096; IT=300; SEC=10
[ "$1" = smoke ] && { R=runs/smoke_n23; NE=256; AN=256; IT=2; SEC=2; }
mkdir -p $R
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v7"
say() { echo "[$(date "+%F %T")] $*"; }
ev() { out=$1; shift; grep -q ODOMSTRESS2DONE $R/$out.txt 2>/dev/null && return; mkdir -p $R/$out; $D/odom_stress.py --policies-only --n-envs $NE --teacher runs/teacher10/model_01800.pt --out $R/$out/r.pt "$@" 2>&1 | grep --line-buffered -E "RES|PATH|OSC|Error|File|Traceback|DONE" > $R/$out.txt; say "$out $(tail -1 $R/$out.txt)"; }
akf() { o=$R/$1; shift; grep -q AKFDONE $o.txt 2>/dev/null || $D/hybrid_kf.py --kf $C/kf4.pt --odom-mix-v 4 --rolling 1e-4 2e-3 --env robot_chain=1 motor_kv=40 --n-envs $AN --iters $IT --seconds $SEC --out $o.pt "$@" > $o.txt 2>&1; say "$o $(grep "AKF eval" $o.txt | tail -1) $(tail -1 $o.txt)"; }
B="--env robot_chain=1 motor_kv=40 imu_age=0.005,0.015 motor_delay=3,4 roller_rolling_friction=5e-4,5e-4"
LV=clean,nominal,mid_slip,moving_obj,person,spin_silent,blind,patch,push,yaw_scale; LV2=$LV,all_bad; LV3=clean,nominal,mid_slip; S="48 49"
[ "$1" = smoke ] && { LV=nominal; LV2=nominal; LV3=nominal; S=48; }
if [ "$1" != smoke ]; then say waiting; until grep -q NIGHT22DONE night22.log; do tmux has-session -t night22 2>/dev/null || { sleep 5; grep -q NIGHT22DONE night22.log || say "night22 ended without NIGHT22DONE, going on"; break; }; sleep 30; done; fi
say start
akf akf1 --seed 0
akf akf1b --seed 1
POL="--policy kf4:ctl@$C/kf4.pt --policy s23:runs/s23/last.pt"
for x in akf1 akf1b; do [ -f $R/$x.pt ] && POL="$POL --policy $x:ctl@$R/$x.pt"; done
for s in $S; do ev eval_n23_lab_$s --seed-base $s --scen lab_square,lab_spin --levels $LV $POL $B imu_batch_p=0; done
ev eval_n23_lab_batch --seed-base 48 --scen lab_square,lab_spin --levels $LV3 $POL $B imu_batch_p=1
ev eval_n23 --seed-base 48 --levels $LV2 $POL $B imu_batch_p=0
echo NIGHT23DONE
