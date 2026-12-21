# 2026-12-15: s19 = s17 recipe + the lab disturbances in training (rope, drag, weak wheel, stronger pushes, longer and
# slipperier patches, heavier payload, lower floor friction); s19r = same + --res-l2 0.3. Code: sim/genesis/rl_lab.
# Then eval_lab: every level, including the new lab levels (harder than training). Waits for the s18 queue.
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
until grep -q -E "^S18(DONE|FAIL)" s18.log; do sleep 60; done
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_lab"
T=runs/teacher10/model_01800.pt; V="--drop-vibration --gz-noise 0.1 --cmd-hold 0.5 --cmd-full 0.4"; W="--reward heading=1.0 position_far=5.0 action_rate=-0.3"
P="--patch-rate 0.15 --push-rate 0.1 --clean-prob 0.2"
E="tug_rate=0.1 tug_f=5,25 tug_s=0.5,3 drag_c=0,15 weak_wheel_p=0.15 push_v=0.05,0.35 push_w=1.0 patch_s=0.3,3 patch_factor=0.05,0.4 payload_kg=0,3 friction_surface=0.2,1.2"
L=nominal,clean,patch,push,patch_push,clean_patch,all_bad,blind,switch,yaw_scale,moving_obj,tilt,mid_slip,low_slip,low_slip_bad,soap,puddle,bumps,push_hard,rope,drag,side_load,weak_wheel,soap_rope,chaos,chaos_bad
it() { tail -1 $1/log.csv 2>/dev/null | cut -d, -f1; }
run() { o=$1; n=$2; shift 2; mkdir -p $o; for try in 1 2 3; do [ "$(it $o)" = $((n-1)) ] && break; $D/"$@" --iters $n --out $o 2>&1 | grep --line-buffered -v -i warn >> $o/stdout.txt; done; echo "[$(date '+%F %T')] $o $(tail -1 $o/log.csv)"; }
run runs/s19 500 finetune_student.py --residual --init runs/s13/last.pt --teacher $T $W $V $P --env $E --ref-jump 0 --pos-err-max 3.0 --seed 1
run runs/s19r 500 finetune_student.py --residual --res-l2 0.03 --init runs/s13/last.pt --teacher $T $W $V $P --env $E --ref-jump 0 --pos-err-max 3.0 --seed 1
POL="--policy kf:ctl@runs/classical/kf.pt --policy s15:runs/s15_res/last.pt --policy s17:runs/s17/last.pt"
for r in s18a s18b s19 s19r; do [ -f runs/$r/last.pt ] && POL="$POL --policy $r:runs/$r/last.pt"; done
mkdir -p runs/eval_lab
$D/odom_stress.py --policies-only --levels $L --n-envs 2048 --teacher $T $POL --seed-base 41 --out runs/eval_lab/r.pt 2>&1 | grep --line-buffered -E "RES|Error|File" > runs/eval_lab.txt
echo "[$(date '+%F %T')] eval_lab done"; echo S19DONE
