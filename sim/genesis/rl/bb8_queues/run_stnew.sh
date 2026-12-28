#!/bin/bash
# 2026-12-28 (code rl_v16): student on a new teacher, same recipe as RES-F (s28): distillation as s13 (130 it), then residual PPO on kf4 (500 it).
# Differences from s28: the teacher (labels and critic) and, because it needs the delay, the robot chain on during distillation too.
# usage: run_stnew.sh TAG TEACHER SEED [N_ENVS ITERS_DISTILL ITERS_PPO]     (smoke: 256 2 7)
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
s=$1; T=$2; seed=$3; ne=${4:-8192}; M=${5:-130}; N=${6:-500}; mkdir -p runs/${s}_dist runs/$s
R="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v16"
fly=$(docker run --rm -e CUDA_VISIBLE_DEVICES= -v $PWD:/work -w /work holodex-rl python -c "import torch; print(int(bool(torch.load('$T', map_location='cpu', weights_only=False).get('priv_inflight'))))" | tail -1)
it() { tail -n1 runs/$1/log.csv 2>/dev/null | cut -d, -f1; }
for try in 1 2 3; do [ "$(it ${s}_dist)" = $((M-1)) ] && break
  $R/train_student.py --backend cuda --arch tf --hist 32 --n-mb 64 --accum 4 --odom-preset gicp_v2 --odom-mix --mem --long 32 --kf runs/classical/kf.pt --teacher $T --n-envs $ne --iters $M --beta-iters 30 --pos-err-max 3.0 --label-clip 1.0 --rolling 1e-4 7e-3 --rolling-per-env --tilt 2 --seed $((seed-1)) --resume --out runs/${s}_dist --env robot_chain=1 motor_kv=40 priv_inflight=$fly 2>&1 | grep --line-buffered -v -i warn >> runs/${s}_dist/stdout.txt
done
echo "[$(date "+%F %T")] ${s}_dist $(tail -1 runs/${s}_dist/log.csv | cut -c1-120)"
[ "$(it ${s}_dist)" = $((M-1)) ] || { echo "$s DISTILL FAILED"; exit 1; }
[ $ne = 8192 ] && n2="" || n2="--n-envs $ne"
for try in 1 2 3; do [ "$(it $s)" = $((N-1)) ] && break
  $R/finetune_student.py --residual --init runs/${s}_dist/last.pt --teacher $T --kf runs/classical/kf4.pt --reward heading=1.0 position_far=5.0 action_rate=-1.0 --gz-noise 0.1 --cmd-hold 0.5 --cmd-full 0.4 --patch-rate 0.15 --push-rate 0.1 --clean-prob 0.2 --ref-jump 0 --pos-err-max 3.0 --rolling 1e-4 2e-3 --seed $seed --odom-mix-v 4 --drop-vibration --res-l2 1.0 --res-l2-calm --iters $N $n2 --out runs/$s --env robot_chain=1 motor_kv=40 2>&1 | grep --line-buffered -v -i warn >> runs/$s/stdout.txt
done
echo "[$(date "+%F %T")] $s $(tail -1 runs/$s/log.csv | cut -c1-120) STNEWDONE"
