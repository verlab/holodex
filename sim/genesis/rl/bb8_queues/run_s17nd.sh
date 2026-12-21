# 2026-12-15: s17nd = s15 recipe with teacher10's critic, no disturbances in training. Isolates the critic from the patches/pushes in s17.
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
until grep -q -E "^S17SEEDSDONE" s17_restart.log; do sleep 60; done
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl"
T=runs/teacher10/model_01800.pt; V="--drop-vibration --gz-noise 0.1 --cmd-hold 0.5 --cmd-full 0.4"; W="--reward heading=1.0 position_far=5.0 action_rate=-0.3"
L=nominal,clean,patch,push,patch_push,clean_patch,all_bad,blind,switch,yaw_scale,moving_obj,tilt,mid_slip,low_slip,low_slip_bad
it() { tail -1 $1/log.csv 2>/dev/null | cut -d, -f1; }
o=runs/s17nd; mkdir -p $o
for try in 1 2 3; do [ "$(it $o)" = 499 ] && break; $D/finetune_student.py --residual --init runs/s13/last.pt --teacher $T $W $V --ref-jump 0 --pos-err-max 3.0 --seed 1 --iters 500 --out $o 2>&1 | grep --line-buffered -v -i warn >> $o/stdout.txt; done
echo "[$(date '+%F %T')] $o $(tail -1 $o/log.csv)"
mkdir -p runs/eval_s17nd
$D/odom_stress.py --policies-only --levels $L --n-envs 2048 --teacher $T --policy kf:ctl@runs/classical/kf.pt --policy s15:runs/s15_res/last.pt --policy s17:runs/s17/last.pt --policy s17nd:$o/last.pt --seed-base 41 --out runs/eval_s17nd/r.pt 2>&1 | grep --line-buffered -E "RES|Error|File" > runs/eval_s17nd.txt
echo "[$(date '+%F %T')] done"; echo S17NDDONE
