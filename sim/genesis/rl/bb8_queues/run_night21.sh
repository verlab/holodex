# 2026-12-20 (code sim/genesis/rl_v6), starts by itself after NIGHT20DONE. One training seed per idea.
# 1) snaking table on the recalibrated floor (s23, s25)  2) pid3: plain PID tuned there
# 3) s27 = s26 + correction penalized only when calm  4) kf4 + s28 = the same with a moving object in the training faults
# 5) evaluations  6) s26v = s26 that still sees the vibration channels, at two physics steps (isolated ablation)
# usage: run_night21.sh [smoke]
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
R=runs; IT=500; TUNE=""; FT=""; NE=2048; PER=80
[ "$1" = smoke ] && { R=runs/smoke_n21; IT=2; TUNE="--gens 1 --sets 8 --n-envs 1024 --seconds 2"; FT="--n-envs 256 --n-mb 2"; NE=256; PER=2; }
mkdir -p $R/classical
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v6"
T=runs/teacher10/model_01800.pt; K3=runs/classical/kf3.pt; K4=$R/classical/kf4.pt; P3=$R/classical/pid3.pt; FLOOR="robot_chain=1 motor_kv=40"
say() { echo "[$(date "+%F %T")] $*"; }
it() { tail -1 $1/log.csv 2>/dev/null | cut -d, -f1; }
run() { o=$1; n=$2; shift 2; mkdir -p $o; for try in 1 2 3; do [ "$(it $o)" = $((n-1)) ] && break; $D/"$@" --iters $n --out $o 2>&1 | grep --line-buffered -v -i warn >> $o/stdout.txt; done; say "$o $(tail -1 $o/log.csv)"; }
ev() { out=$1; shift; grep -q ODOMSTRESS2DONE $R/$out.txt 2>/dev/null && return; mkdir -p $R/$out; $D/odom_stress.py --policies-only --n-envs $NE --teacher $T --out $R/$out/r.pt "$@" 2>&1 | grep --line-buffered -E "RES|PATH|OSC|Error|File|Traceback|DONE" > $R/$out.txt; say "$out $(tail -1 $R/$out.txt)"; }
tune() { o=$1; shift; [ -f $o ] || $D/classical.py "$@" --rolling 1e-4 2e-3 --env $FLOOR $TUNE --out $o > ${o%.pt}.txt 2>&1; say "$o $(tail -1 ${o%.pt}.txt)"; }
# s <name> <kf> <odom mix> <extra...>
s() { x=$1; k=$2; m=$3; shift 3; [ -f $k ] || { say "$x skipped: no $k"; return; }
  run $R/$x $IT finetune_student.py --residual --init runs/s13/last.pt --teacher $T --kf $k --reward heading=1.0 position_far=5.0 action_rate=-1.0 --gz-noise 0.1 --cmd-hold 0.5 --cmd-full 0.4 --patch-rate 0.15 --push-rate 0.1 --clean-prob 0.2 --ref-jump 0 --pos-err-max 3.0 --rolling 1e-4 2e-3 --seed 1 --odom-mix-v $m "$@" $FT --env $FLOOR; }
if [ "$1" != smoke ]; then say waiting; until grep -q NIGHT20DONE night20.log; do tmux has-session -t night20 2>/dev/null || { sleep 5; grep -q NIGHT20DONE night20.log || say "night20 ended without NIGHT20DONE, going on"; break; }; sleep 30; done; fi
say start
for x in s23 s25; do grep -q REALREPLAYDONE $R/replay3_$x.txt 2>/dev/null && continue; $D/real_replay.py --kf $K3 --student $x:runs/$x/last.pt --levels clean --per $PER --env motor_kv=40 --out $R/replay3_$x/r.pt 2>&1 | grep --line-buffered -E "^SIM|^LINK|DONE|Error|File|assert" > $R/replay3_$x.txt; say "replay3_$x $(tail -1 $R/replay3_$x.txt | cut -c1-60)"; done
tune $P3 --kind pid
s s27 $K3 3 --drop-vibration --res-l2 1.0 --res-l2-calm
tune $K4 --kind kf --init $K3 --odom-mix-v 4
s s28 $K4 4 --drop-vibration --res-l2 1.0 --res-l2-calm
POL=""; add() { [ -f ${2#ctl@} ] && POL="$POL --policy $1:$2"; }
add pid3 ctl@$P3; add kf3 ctl@$K3; add kf4 ctl@$K4; add s26 runs/s26/last.pt; add s27 $R/s27/last.pt; add s28 $R/s28/last.pt
ROBOT="--env $FLOOR imu_batch_p=0 imu_age=0.005,0.015 motor_delay=3,4 roller_rolling_friction=5e-4,5e-4"
LV=clean,nominal,mid_slip,moving_obj,person,spin_silent,blind,patch,push; LV2=$LV,yaw_scale,all_bad
[ "$1" = smoke ] && { LV=person; LV2=moving_obj; }
ev eval_n21_lab --seed-base 46 --scen lab_square,lab_spin --levels $LV $POL $ROBOT
ev eval_n21 --seed-base 46 --levels $LV2 $POL $ROBOT
s s26v $K3 3
POL=""; add kf3 ctl@$K3; add s26 runs/s26/last.pt; add s26v $R/s26v/last.pt
LV=clean,nominal,mid_slip; [ "$1" = smoke ] && LV=nominal
for dt in 0.005 0.002; do ev eval_vib_$dt --seed-base 47 --levels $LV $POL $ROBOT dt=$dt; done
echo NIGHT21DONE
