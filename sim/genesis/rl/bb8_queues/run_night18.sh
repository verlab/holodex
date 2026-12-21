# Night 2026-12-17/18 (code sim/genesis/rl_v3b = repo 10eb6fc). After eval_spin:
# 1) eval_lab: the real-robot course (lab_square, lab_spin) in sim for kf and current students -> sim-vs-real table
# 2) s22 = s21 recipe (residual, res-l2 calm) + --odom-mix-v 3 (silent GICP divergence on spins, gicp_v3 calibration)
# 3) s23 = s17 recipe + --odom-mix-v 3
# 4) eval_s22: kf/s17/s21/s22/s23 on 12 levels (incl. spin_fail/spin_silent), then on the lab course
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
until grep -q "^SPINDONE" spin.log; do sleep 60; done
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v3b"
T=runs/teacher10/model_01800.pt; V="--drop-vibration --gz-noise 0.1 --cmd-hold 0.5 --cmd-full 0.4"; W="--reward heading=1.0 position_far=5.0 action_rate=-0.3"
P="--patch-rate 0.15 --push-rate 0.1 --clean-prob 0.2"
it() { tail -1 $1/log.csv 2>/dev/null | cut -d, -f1; }
run() { o=$1; n=$2; shift 2; mkdir -p $o; for try in 1 2 3; do [ "$(it $o)" = $((n-1)) ] && break; $D/"$@" --iters $n --out $o 2>&1 | grep --line-buffered -v -i warn >> $o/stdout.txt; done; echo "[$(date "+%F %T")] $o $(tail -1 $o/log.csv)"; }
ev() { out=$1; shift; mkdir -p runs/$out; $D/odom_stress.py --policies-only --n-envs 2048 --teacher $T --seed-base 43 --out runs/$out/r.pt "$@" 2>&1 | grep --line-buffered -E "RES|Error|File|Traceback" > runs/$out.txt; echo "[$(date "+%F %T")] $out done"; }
echo "[$(date "+%F %T")] start"
POL="--policy kf:ctl@runs/classical/kf.pt --policy s15:runs/s15_res/last.pt --policy s17:runs/s17/last.pt --policy s20:runs/s20/last.pt --policy s21:runs/s21/last.pt"
ev eval_lab --scen lab_square,lab_spin --levels nominal,clean,low_slip,yaw_scale,spin_fail,spin_silent $POL
run runs/s22 500 finetune_student.py --residual --res-l2 1.0 --res-l2-calm --init runs/s13/last.pt --teacher $T $W $V $P --ref-jump 0 --pos-err-max 3.0 --seed 1 --odom-mix-v 3
run runs/s23 500 finetune_student.py --residual --init runs/s13/last.pt --teacher $T $W $V $P --ref-jump 0 --pos-err-max 3.0 --seed 1 --odom-mix-v 3
POL2="--policy kf:ctl@runs/classical/kf.pt --policy s17:runs/s17/last.pt --policy s21:runs/s21/last.pt"
for r in s22 s23; do [ -f runs/$r/last.pt ] && POL2="$POL2 --policy $r:runs/$r/last.pt"; done
ev eval_s22 --levels nominal,clean,all_bad,blind,switch,yaw_scale,moving_obj,spin_fail,spin_silent,patch,push,low_slip $POL2
ev eval_s22_lab --scen lab_square,lab_spin --levels nominal,clean,spin_fail,spin_silent $POL2
echo NIGHT18DONE
