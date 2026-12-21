# 2026-12-20 (code sim/genesis/rl_v6), starts by itself after NIGHT21DONE: s23 x kf4 in the same run. No training.
# lab course with two evaluation seeds, varied course, and the IMU in batches (old firmware). usage: run_night22.sh [smoke]
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
R=runs; NE=2048; C=runs/classical
[ "$1" = smoke ] && { R=runs/smoke_n22; NE=256; }
mkdir -p $R
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v6"
say() { echo "[$(date "+%F %T")] $*"; }
ev() { out=$1; shift; grep -q ODOMSTRESS2DONE $R/$out.txt 2>/dev/null && return; mkdir -p $R/$out; $D/odom_stress.py --policies-only --n-envs $NE --teacher runs/teacher10/model_01800.pt --out $R/$out/r.pt "$@" 2>&1 | grep --line-buffered -E "RES|PATH|OSC|Error|File|Traceback|DONE" > $R/$out.txt; say "$out $(tail -1 $R/$out.txt)"; }
POL="--policy kf3:ctl@$C/kf3.pt --policy kf4:ctl@$C/kf4.pt --policy s23:runs/s23/last.pt --policy s28:runs/s28/last.pt"
B="--env robot_chain=1 motor_kv=40 imu_age=0.005,0.015 motor_delay=3,4 roller_rolling_friction=5e-4,5e-4"
LV=clean,nominal,mid_slip,moving_obj,person,spin_silent,blind,patch,push,yaw_scale; LV2=$LV,all_bad; LV3=clean,nominal,mid_slip; S="48 49"
[ "$1" = smoke ] && { LV=nominal; LV2=nominal; LV3=nominal; S=48; }
if [ "$1" != smoke ]; then say waiting; until grep -q NIGHT21DONE night21.log; do tmux has-session -t night21 2>/dev/null || { sleep 5; grep -q NIGHT21DONE night21.log || say "night21 ended without NIGHT21DONE, going on"; break; }; sleep 30; done; fi
say start
for s in $S; do ev eval_n22_lab_$s --seed-base $s --scen lab_square,lab_spin --levels $LV $POL $B imu_batch_p=0; done
ev eval_n22_lab_batch --seed-base 48 --scen lab_square,lab_spin --levels $LV3 $POL $B imu_batch_p=1
ev eval_n22 --seed-base 48 --levels $LV2 $POL $B imu_batch_p=0
echo NIGHT22DONE
