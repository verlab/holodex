. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt; mkdir -p runs
D="docker run --rm --gpus all -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl"
T=/old/teacher4_bb8/model_00400.pt
$D/train_student.py --backend cuda --arch tf --hist 32 --n-mb 64 --odom-preset gicp_v2 --odom-mix --mem --long 32 --pos-err-max 1.0 --rolling 5e-4 1e-2 --rolling-resample 2 --teacher $T --n-envs 8192 --iters 12 --out runs/smoke 2>&1 | grep -v -i warn | tail -15
cat runs/smoke/log.csv
$D/odom_stress.py --policies-only --n-envs 256 --teacher $T --policy s7v2:/old/student7_tf_gicp_v2/last.pt --policy smoke:runs/smoke/last.pt --out runs/smoke_eval/r.pt 2>&1 | grep -E "RES|Error|Trace|DONE|File"
echo SMOKEDONE
