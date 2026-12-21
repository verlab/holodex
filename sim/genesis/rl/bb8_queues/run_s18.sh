# 2026-12-15: s18 = s17 recipe + --res-l2 (penalty on the size of the correction over the Kalman controller):
# leave the Kalman controller alone unless correcting pays. Two weights. Waits for the s17nd queue.
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
until grep -q -E "^S17NDDONE" s17nd.log; do sleep 60; done
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl"
T=runs/teacher10/model_01800.pt; V="--drop-vibration --gz-noise 0.1 --cmd-hold 0.5 --cmd-full 0.4"; W="--reward heading=1.0 position_far=5.0 action_rate=-0.3"
P="--patch-rate 0.15 --push-rate 0.1 --clean-prob 0.2"
L=nominal,clean,patch,push,patch_push,clean_patch,all_bad,blind,switch,yaw_scale,moving_obj,tilt,mid_slip,low_slip,low_slip_bad
it() { tail -1 $1/log.csv 2>/dev/null | cut -d, -f1; }
run() { o=$1; n=$2; shift 2; mkdir -p $o; for try in 1 2 3; do [ "$(it $o)" = $((n-1)) ] && break; $D/"$@" --iters $n --out $o 2>&1 | grep --line-buffered -v -i warn >> $o/stdout.txt; done; echo "[$(date '+%F %T')] $o $(tail -1 $o/log.csv)"; }
run runs/smoke_s18 8 finetune_student.py --residual --res-l2 1.0 --init runs/s13/last.pt --teacher $T $W $V $P --ref-jump 0 --pos-err-max 3.0 --seed 1 --n-envs 512 --critic-iters 2
[ "$(it runs/smoke_s18)" = 7 ] || { echo S18FAIL; exit 1; }
run runs/s18a 500 finetune_student.py --residual --res-l2 0.1 --init runs/s13/last.pt --teacher $T $W $V $P --ref-jump 0 --pos-err-max 3.0 --seed 1
run runs/s18b 500 finetune_student.py --residual --res-l2 1.0 --init runs/s13/last.pt --teacher $T $W $V $P --ref-jump 0 --pos-err-max 3.0 --seed 1
mkdir -p runs/eval_s18
$D/odom_stress.py --policies-only --levels $L --n-envs 2048 --teacher $T --policy kf:ctl@runs/classical/kf.pt --policy s15:runs/s15_res/last.pt --policy s17:runs/s17/last.pt --policy s18a:runs/s18a/last.pt --policy s18b:runs/s18b/last.pt --seed-base 41 --out runs/eval_s18/r.pt 2>&1 | grep --line-buffered -E "RES|Error|File" > runs/eval_s18.txt
echo "[$(date '+%F %T')] eval_s18 done"; echo S18DONE
