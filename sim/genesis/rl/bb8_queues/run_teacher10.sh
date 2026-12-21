# 2026-12-15: teacher10 = teacher9 it1200 fine-tuned with friction patches, pushes and 20% clean (no-slip) episodes; then eval vs kf. Waits for run_disturb.sh.
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
until grep -q -E "^DISTURB(DONE|FAIL)" disturb.log; do sleep 60; done
grep -q "^DISTURBFAIL" disturb.log && { echo "eval smoke failed, teacher10 not started"; echo T10FAIL; exit 1; }
for f in holodex_env.py train_teacher.py; do cp sim/genesis/rl/$f.next sim/genesis/rl/$f; done
echo "[$(date '+%F %T')] start"
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl"
o=runs/teacher10; mkdir -p $o
for try in 1 2 3; do [ -f $o/model_01800.pt ] && break
  from=runs/teacher9/model_01200.pt; [ -s $o/last.pt ] && from=$o/last.pt
  $D/train_teacher.py --backend cuda --dt 0.005 --n-envs 8192 --action-scale 10 --reward heading=1.0 position_far=5.0 action_rate=-0.3 --pos-err-max 1.0 --ref-jump 0.5 --rolling 1e-4 7e-3 --rolling-per-env --patch-rate 0.15 --push-rate 0.1 --clean-prob 0.2 --resume $from --iters 1801 --save-every 50 --out $o 2>&1 | grep --line-buffered -v -i warn >> $o/stdout.txt
done
echo "[$(date '+%F %T')] trained $(tail -1 $o/log.csv)"
mkdir -p runs/eval_t10
$D/odom_stress.py --policies-only --levels nominal,clean,patch,push,patch_push,clean_patch --n-envs 2048 --teacher $o/model_01800.pt --policy kf:ctl@runs/classical/kf.pt --seed-base 37 --out runs/eval_t10/r.pt 2>&1 | grep --line-buffered -E "RES|Error|File" > runs/eval_t10.txt
echo "[$(date '+%F %T')] done"; echo T10DONE
