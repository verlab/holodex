# 2026-12-18: kf vs current students under the real spin failure model (gicp_v3, silent GICP divergence); nominal as a
# check against eval_s20 (same seeds 41, same teacher). Code: sim/genesis/rl_v3 (repo 11ac926).
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v3"
T=runs/teacher10/model_01800.pt
POL="--policy kf:ctl@runs/classical/kf.pt --policy s15:runs/s15_res/last.pt --policy s17:runs/s17/last.pt --policy s20:runs/s20/last.pt --policy s21:runs/s21/last.pt"
mkdir -p runs/eval_spin
echo "[$(date "+%F %T")] start"
$D/odom_stress.py --policies-only --levels nominal,spin_fail,spin_silent --n-envs 2048 --teacher $T $POL --seed-base 41 --out runs/eval_spin/r.pt 2>&1 | grep --line-buffered -E "RES|Error|File|Traceback" > runs/eval_spin.txt
echo "[$(date "+%F %T")] done"; echo SPINDONE
