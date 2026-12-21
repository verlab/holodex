# Night 2026-12-18/19 (code sim/genesis/rl_v4): training with the robot's delays, ramp and wheel limit (EnvCfg.robot_chain)
# 1) kf2: the Kalman controller re-tuned in the same environment  2) s24: recipe of s23 + delays, on top of kf2
# 3) s25: s24 with action_rate -1.0 (useless wheel motion)  4) evaluations with the delays of the robot (fw 2.3.5) 5) real_replay
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v4"
T=runs/teacher10/model_01800.pt; V="--drop-vibration --gz-noise 0.1 --cmd-hold 0.5 --cmd-full 0.4"
P="--patch-rate 0.15 --push-rate 0.1 --clean-prob 0.2"; K2=runs/classical/kf2.pt
say() { echo "[$(date "+%F %T")] $*"; }
it() { tail -1 $1/log.csv 2>/dev/null | cut -d, -f1; }
run() { o=$1; n=$2; shift 2; mkdir -p $o; for try in 1 2 3; do [ "$(it $o)" = $((n-1)) ] && break; $D/"$@" --iters $n --out $o 2>&1 | grep --line-buffered -v -i warn >> $o/stdout.txt; done; say "$o $(tail -1 $o/log.csv)"; }
ev() { out=$1; shift; mkdir -p runs/$out; $D/odom_stress.py --policies-only --n-envs 2048 --teacher $T --seed-base 44 --out runs/$out/r.pt "$@" 2>&1 | grep --line-buffered -E "RES|PATH|Error|File|Traceback|DONE" > runs/$out.txt; say "$out $(tail -1 runs/$out.txt)"; }
say start
[ -f $K2 ] || $D/classical.py --kind kf --init runs/classical/kf.pt --env robot_chain=1 --out $K2 > runs/classical/kf2.txt 2>&1
say "kf2 $(tail -1 runs/classical/kf2.txt)"; [ -f $K2 ] || { say "no kf2, stop"; exit 1; }
s() { o=$1; ar=$2; run runs/$o 500 finetune_student.py --residual --init runs/s13/last.pt --teacher $T --kf $K2 --reward heading=1.0 position_far=5.0 action_rate=$ar $V $P --ref-jump 0 --pos-err-max 3.0 --seed 1 --odom-mix-v 3 --env robot_chain=1; }
s s24 -0.3
s s25 -1.0
POL="--policy kf:ctl@runs/classical/kf.pt --policy kf2:ctl@$K2 --policy s23:runs/s23/last.pt"
for x in s24 s25; do [ -f runs/$x/last.pt ] && POL="$POL --policy $x:runs/$x/last.pt"; done
ROBOT="--env robot_chain=1 imu_batch_p=0 imu_age=0.005,0.015 motor_delay=3,5"
ev eval_n19_lab --scen lab_square,lab_spin --levels clean,low_slip,nominal,moving_obj,spin_silent $POL $ROBOT
for x in s24 s25; do [ -f runs/$x/last.pt ] && $D/real_replay.py --kf $K2 --student $x:runs/$x/last.pt --levels clean,low_slip --out runs/replay_$x/r.pt 2>&1 | grep --line-buffered -E "^SIM|^LINK|DONE|Error|File|assert" > runs/replay_$x.txt; say "replay_$x $(tail -1 runs/replay_$x.txt | cut -c1-60)"; done
ev eval_n19 --levels clean,low_slip,nominal,moving_obj,all_bad,blind,patch,push,spin_silent $POL $ROBOT
echo NIGHT19DONE
