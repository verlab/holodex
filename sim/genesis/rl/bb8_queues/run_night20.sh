# Night 2026-12-19/20 (code sim/genesis/rl_v5): floor recalibrated against the robot (motor_kv 40, rolling 1e-4..2e-3)
# 1) kf3: Kalman re-tuned there  2) s26, s26b, s26c: recipe of s25 (delays, action_rate -1.0) on kf3, seeds 1-3  3) evaluations
# usage: run_night20.sh [smoke]
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
R=runs; IT=500; TUNE=""; FT=""; NE=2560; [ "$1" = smoke ] && { R=runs/smoke_n20; IT=2; TUNE="--gens 1 --sets 8 --n-envs 1024 --seconds 2"; FT="--n-envs 256 --n-mb 2"; NE=128; }
mkdir -p $R/classical
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v5"
T=runs/teacher10/model_01800.pt; V="--drop-vibration --gz-noise 0.1 --cmd-hold 0.5 --cmd-full 0.4"
P="--patch-rate 0.15 --push-rate 0.1 --clean-prob 0.2"; K3=$R/classical/kf3.pt; FLOOR="robot_chain=1 motor_kv=40"
say() { echo "[$(date "+%F %T")] $*"; }
it() { tail -1 $1/log.csv 2>/dev/null | cut -d, -f1; }
run() { o=$1; n=$2; shift 2; mkdir -p $o; for try in 1 2 3; do [ "$(it $o)" = $((n-1)) ] && break; $D/"$@" --iters $n --out $o 2>&1 | grep --line-buffered -v -i warn >> $o/stdout.txt; done; say "$o $(tail -1 $o/log.csv)"; }
ev() { out=$1; shift; mkdir -p $R/$out; $D/odom_stress.py --policies-only --n-envs $NE --teacher $T --out $R/$out/r.pt "$@" 2>&1 | grep --line-buffered -E "RES|PATH|OSC|Error|File|Traceback|DONE" > $R/$out.txt; say "$out $(tail -1 $R/$out.txt)"; }
say start
[ -f $K3 ] || $D/classical.py --kind kf --init runs/classical/kf2.pt --rolling 1e-4 2e-3 --env $FLOOR $TUNE --out $K3 > $R/classical/kf3.txt 2>&1
say "kf3 $(tail -1 $R/classical/kf3.txt)"; [ -f $K3 ] || { say "no kf3, stop"; exit 1; }
s() { run $R/$1 $IT finetune_student.py --residual --init runs/s13/last.pt --teacher $T --kf $K3 --reward heading=1.0 position_far=5.0 action_rate=-1.0 $V $P --ref-jump 0 --pos-err-max 3.0 --rolling 1e-4 2e-3 --seed $2 --odom-mix-v 3 $FT --env $FLOOR; }
s s26 1; s s26b 2; s s26c 3
POL="--policy kf2:ctl@runs/classical/kf2.pt --policy kf3:ctl@$K3 --policy s23:runs/s23/last.pt --policy s25:runs/s25/last.pt"
for x in s26 s26b s26c; do [ -f $R/$x/last.pt ] && POL="$POL --policy $x:$R/$x/last.pt"; done
ROBOT="--env $FLOOR imu_batch_p=0 imu_age=0.005,0.015 motor_delay=3,4 roller_rolling_friction=5e-4,5e-4"
LV=clean,nominal,mid_slip,moving_obj,yaw_scale,spin_silent,blind; LV2=clean,nominal,mid_slip,moving_obj,yaw_scale,spin_silent,blind,patch,push,all_bad
[ "$1" = smoke ] && { LV=nominal; LV2=patch; }
ev eval_n20_lab_a --seed-base 44 --scen lab_square,lab_spin --levels $LV $POL $ROBOT
ev eval_n20_lab_b --seed-base 45 --scen lab_square,lab_spin --levels $LV $POL $ROBOT
ev eval_n20 --seed-base 44 --levels $LV2 $POL $ROBOT
[ "$1" = smoke ] || for x in s26 s26b s26c; do [ -f $R/$x/last.pt ] && $D/real_replay.py --kf $K3 --student $x:$R/$x/last.pt --levels clean,low_slip --env motor_kv=40 --out $R/replay_$x/r.pt 2>&1 | grep --line-buffered -E "^SIM|^LINK|DONE|Error|File|assert" > $R/replay_$x.txt; say "replay_$x $(tail -1 $R/replay_$x.txt | cut -c1-60)"; done
echo NIGHT20DONE
