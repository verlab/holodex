# Day 2026-12-18 (code sim/genesis/rl_v3c = repo 924d86c: odom_stress also prints PATH = mean/max error along the run)
# 1) eval_path_lab: robot course, kf and current students, path error  2) s23 with training seeds 2 and 3
# 3) eval_s23seeds (12 levels, same base/levels as eval_s22) and eval_s23seeds_lab
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v3c"
T=runs/teacher10/model_01800.pt; V="--drop-vibration --gz-noise 0.1 --cmd-hold 0.5 --cmd-full 0.4"; W="--reward heading=1.0 position_far=5.0 action_rate=-0.3"
P="--patch-rate 0.15 --push-rate 0.1 --clean-prob 0.2"
it() { tail -1 $1/log.csv 2>/dev/null | cut -d, -f1; }
run() { o=$1; n=$2; shift 2; mkdir -p $o; for try in 1 2 3; do [ "$(it $o)" = $((n-1)) ] && break; $D/"$@" --iters $n --out $o 2>&1 | grep --line-buffered -v -i warn >> $o/stdout.txt; done; echo "[$(date "+%F %T")] $o $(tail -1 $o/log.csv)"; }
ev() { out=$1; shift; mkdir -p runs/$out; $D/odom_stress.py --policies-only --n-envs 2048 --teacher $T --seed-base 43 --out runs/$out/r.pt "$@" 2>&1 | grep --line-buffered -E "RES|PATH|Error|File|Traceback|DONE" > runs/$out.txt; echo "[$(date "+%F %T")] $out $(tail -1 runs/$out.txt)"; }
echo "[$(date "+%F %T")] start"
LAB="--scen lab_square,lab_spin --levels nominal,clean,low_slip,moving_obj,spin_silent"
K="--policy kf:ctl@runs/classical/kf.pt"
ev eval_path_lab $LAB $K --policy s15:runs/s15_res/last.pt --policy s17:runs/s17/last.pt --policy s21:runs/s21/last.pt --policy s23:runs/s23/last.pt
for s in 2 3; do run runs/s23_seed$s 500 finetune_student.py --residual --init runs/s13/last.pt --teacher $T $W $V $P --ref-jump 0 --pos-err-max 3.0 --seed $s --odom-mix-v 3; done
POL="$K --policy s17:runs/s17/last.pt --policy s17b:runs/s17_seed2/last.pt --policy s17c:runs/s17_seed3/last.pt --policy s23:runs/s23/last.pt"
[ -f runs/s23_seed2/last.pt ] && POL="$POL --policy s23b:runs/s23_seed2/last.pt"
[ -f runs/s23_seed3/last.pt ] && POL="$POL --policy s23c:runs/s23_seed3/last.pt"
ev eval_s23seeds --levels nominal,clean,all_bad,blind,switch,yaw_scale,moving_obj,spin_fail,spin_silent,patch,push,low_slip $POL
ev eval_s23seeds_lab $LAB $POL
echo DAY18DONE
