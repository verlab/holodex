. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt; mkdir -p runs
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl"
T=/old/teacher4_bb8/model_00400.pt
C="--backend cuda --arch tf --hist 32 --n-mb 64 --odom-preset gicp_v2 --teacher $T --n-envs 8192 --pos-err-max 1.0 --odom-mix --rolling 5e-4 1e-2 --rolling-resample 2 --mem --long 32"
for x in "a --accum 4 --iters 5" "big --accum 8 --d 256 --layers 4 --iters 4"; do set -- $x; n=$1; shift
 $D/train_student.py $C "$@" --out runs/smoke_$n 2>&1 | grep -v -i warn | tail -4
 cat runs/smoke_$n/log.csv
done
$D/odom_stress.py --policies-only --n-envs 256 --teacher $T --policy s7v2:/old/student7_tf_gicp_v2/last.pt --policy smoke:runs/smoke_a/last.pt --out runs/smoke_eval/r.pt 2>&1 | grep -E "RES|Error|Trace|DONE|File"
echo SMOKEDONE
