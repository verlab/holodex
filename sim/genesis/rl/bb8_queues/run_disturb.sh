# 2026-12-15: s15 (3 seeds) vs kf vs IK on a clean robot (no slip) and under mid-episode disturbances (friction patches, pushes). New draws, base 37.
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
echo "[$(date '+%F %T')] start"
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl"
T=runs/teacher9/model_01200.pt
P="--teacher $T --policy kf:ctl@runs/classical/kf.pt --policy s15:runs/s15_res/last.pt --policy s15b:runs/s15_res_seed2/last.pt --policy s15c:runs/s15_res_seed3/last.pt"
mkdir -p runs/eval_disturb
# smoke: 256 robots, the new code paths only; stop if it breaks
$D/odom_stress.py --policies-only --levels clean,patch_push --n-envs 256 $P --seed-base 1 --out runs/eval_disturb/smoke.pt > runs/eval_disturb/smoke.txt 2>&1
grep -q "RES patch_push" runs/eval_disturb/smoke.txt || { echo "smoke failed"; tail -20 runs/eval_disturb/smoke.txt; echo DISTURBFAIL; exit 1; }
$D/odom_stress.py --policies-only --levels nominal,clean,patch,push,patch_push,clean_patch --n-envs 2048 $P --seed-base 37 --out runs/eval_disturb/r.pt 2>&1 | grep --line-buffered -E "RES|Error|File" > runs/eval_disturb.txt
echo "[$(date '+%F %T')] done"; echo DISTURBDONE
