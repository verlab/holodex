# 2026-12-16 (v3, 22:40): + teacher11 (rl_t11 code: teacher10 + rope/drag wrench in PRIV, fine-tuned 600 it with the
# lab disturbances), then eval_t11 (teacher11 vs kf, 26 levels), then eval_s20.
# (v2, 21:50): + s21 = s17 recipe (no lab disturbances) + --res-l2 1.0 --res-l2-calm, because s19 (lab recipe)
# lost the odometry gains of s17 (yaw_scale 31 vs 13) in the partial eval_lab. One eval for both.
# s20 = s19 recipe + --res-l2 1.0 --res-l2-calm (penalty on the correction only where nothing needs
# correcting: clean episode, no patch/rope/recent push, trustworthy odometry). Goal: kf in nominal, s17 gains elsewhere.
# Code: sim/genesis/rl_s20. Then eval_s20 on all 26 levels. Waits for the s19 queue.
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
until grep -q -E "^S19(DONE|FAIL)" s19.log; do sleep 60; done
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_s20"
T=runs/teacher10/model_01800.pt; V="--drop-vibration --gz-noise 0.1 --cmd-hold 0.5 --cmd-full 0.4"; W="--reward heading=1.0 position_far=5.0 action_rate=-0.3"
P="--patch-rate 0.15 --push-rate 0.1 --clean-prob 0.2"
E="tug_rate=0.1 tug_f=5,25 tug_s=0.5,3 drag_c=0,15 weak_wheel_p=0.15 push_v=0.05,0.35 push_w=1.0 patch_s=0.3,3 patch_factor=0.05,0.4 payload_kg=0,3 friction_surface=0.2,1.2"
L=nominal,clean,patch,push,patch_push,clean_patch,all_bad,blind,switch,yaw_scale,moving_obj,tilt,mid_slip,low_slip,low_slip_bad,soap,puddle,bumps,push_hard,rope,drag,side_load,weak_wheel,soap_rope,chaos,chaos_bad
it() { tail -1 $1/log.csv 2>/dev/null | cut -d, -f1; }
run() { o=$1; n=$2; shift 2; mkdir -p $o; for try in 1 2 3; do [ "$(it $o)" = $((n-1)) ] && break; $D/"$@" --iters $n --out $o 2>&1 | grep --line-buffered -v -i warn >> $o/stdout.txt; done; echo "[$(date '+%F %T')] $o $(tail -1 $o/log.csv)"; }
run runs/s20 500 finetune_student.py --residual --res-l2 1.0 --res-l2-calm --init runs/s13/last.pt --teacher $T $W $V $P --env $E --ref-jump 0 --pos-err-max 3.0 --seed 1
run runs/s21 500 finetune_student.py --residual --res-l2 1.0 --res-l2-calm --init runs/s13/last.pt --teacher $T $W $V $P --ref-jump 0 --pos-err-max 3.0 --seed 1
Dt="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_t11"
o=runs/teacher11; mkdir -p $o
for try in 1 2 3; do [ -f $o/model_02400.pt ] && break
  from=runs/teacher10/model_01800.pt; [ -s $o/last.pt ] && from=$o/last.pt
  $Dt/train_teacher.py --backend cuda --dt 0.005 --n-envs 8192 --action-scale 10 --reward heading=1.0 position_far=5.0 action_rate=-0.3 --pos-err-max 1.0 --ref-jump 0.5 --rolling 1e-4 7e-3 --rolling-per-env --patch-rate 0.15 --push-rate 0.1 --clean-prob 0.2 --env $E priv_wrench=1 --resume $from --iters 2401 --save-every 50 --out $o 2>&1 | grep --line-buffered -v -i warn >> $o/stdout.txt
done
echo "[$(date '+%F %T')] teacher11 $(tail -1 $o/log.csv)"
mkdir -p runs/eval_t11
[ -f $o/model_02400.pt ] && $Dt/odom_stress.py --policies-only --levels $L --n-envs 2048 --teacher $o/model_02400.pt --policy kf:ctl@runs/classical/kf.pt --seed-base 41 --out runs/eval_t11/r.pt 2>&1 | grep --line-buffered -E "RES|Error|File" > runs/eval_t11.txt
echo "[$(date '+%F %T')] eval_t11 done"
POL="--policy kf:ctl@runs/classical/kf.pt --policy s15:runs/s15_res/last.pt --policy s17:runs/s17/last.pt --policy s18b:runs/s18b/last.pt"
for r in s19 s19r s20 s21; do [ -f runs/$r/last.pt ] && POL="$POL --policy $r:runs/$r/last.pt"; done
mkdir -p runs/eval_s20
$D/odom_stress.py --policies-only --levels $L --n-envs 2048 --teacher $T $POL --seed-base 41 --out runs/eval_s20/r.pt 2>&1 | grep --line-buffered -E "RES|Error|File" > runs/eval_s20.txt
echo "[$(date '+%F %T')] eval_s20 done"; echo S20DONE
