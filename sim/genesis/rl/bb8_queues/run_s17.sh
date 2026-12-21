# 2026-12-15: s17 = correction over the kf (as s15) with teacher10's critic and patches/pushes/clean episodes in training.
# Then eval (6 disturbance levels + the 10 old ones, base 41), then seeds 2 and 3 and their eval.
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
until grep -q -E "^T10(DONE|FAIL)" t10.log; do sleep 60; done
grep -q "^T10FAIL" t10.log && { echo S17FAIL; exit 1; }
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl"
T=runs/teacher10/model_01800.pt; V="--drop-vibration --gz-noise 0.1 --cmd-hold 0.5 --cmd-full 0.4"; W="--reward heading=1.0 position_far=5.0 action_rate=-0.3"
P="--patch-rate 0.15 --push-rate 0.1 --clean-prob 0.2"
L=nominal,clean,patch,push,patch_push,clean_patch,all_bad,blind,switch,yaw_scale,moving_obj,tilt,mid_slip,low_slip,low_slip_bad
it() { tail -1 $1/log.csv 2>/dev/null | cut -d, -f1; }
run() { o=$1; n=$2; shift 2; mkdir -p $o; for try in 1 2 3; do [ "$(it $o)" = $((n-1)) ] && break; $D/"$@" --iters $n --out $o 2>&1 | grep --line-buffered -v -i warn >> $o/stdout.txt; done; echo "[$(date '+%F %T')] $o $(tail -1 $o/log.csv)"; }
run runs/s17 500 finetune_student.py --residual --init runs/s13/last.pt --teacher $T $W $V $P --ref-jump 0 --pos-err-max 3.0 --seed 1
mkdir -p runs/eval_s17
$D/odom_stress.py --policies-only --levels $L --n-envs 2048 --teacher $T --policy kf:ctl@runs/classical/kf.pt --policy s15:runs/s15_res/last.pt --policy s17:runs/s17/last.pt --seed-base 41 --out runs/eval_s17/r.pt 2>&1 | grep --line-buffered -E "RES|Error|File" > runs/eval_s17.txt
echo "[$(date '+%F %T')] eval_s17 done"; echo S17DONE
run runs/s17_seed2 500 finetune_student.py --residual --init runs/s13/last.pt --teacher $T $W $V $P --ref-jump 0 --pos-err-max 3.0 --seed 2
run runs/s17_seed3 500 finetune_student.py --residual --init runs/s13/last.pt --teacher $T $W $V $P --ref-jump 0 --pos-err-max 3.0 --seed 3
mkdir -p runs/eval_s17seeds
$D/odom_stress.py --policies-only --levels $L --n-envs 2048 --teacher $T --policy kf:ctl@runs/classical/kf.pt --policy s15b:runs/s15_res_seed2/last.pt --policy s15c:runs/s15_res_seed3/last.pt --policy s17b:runs/s17_seed2/last.pt --policy s17c:runs/s17_seed3/last.pt --seed-base 41 --out runs/eval_s17seeds/r.pt 2>&1 | grep --line-buffered -E "RES|Error|File" > runs/eval_s17seeds.txt
echo "[$(date '+%F %T')] eval_s17seeds done"; echo S17SEEDSDONE
