#!/bin/bash
# 2026-12-28 (code rl_v16): which training flaw keeps the privileged teacher behind kf4? Every arm starts from teacher12 (2400), same budget,
# floor and disturbances; one fix is added at a time:
#   v0 nothing (more iterations only)   v1 exploration std capped at 0.25   v2 = v1 + the teacher sees its delay and the commands in flight
#   v3 = v2 + the network corrects a control law on the true state, starting at zero
#   v4 = v3 + reward aligned with J (|heading| costs as |position|; no fine speed term, which punishes recovering position)
#   and exploration std capped at 0.05: v3 at ~0.17 (1.7 rad/s per wheel) lost reward against its own starting law (reward_check.py).   usage: run_t13.sh ARM ITERS N_ENVS [OUT] [extra train args]
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
v=$1; it=$2; ne=$3; o=${4:-runs/t13_$v}; shift 4; mkdir -p $o
case $v in v0) X="";; v1) X="--std-max 0.25";; v2) X="--std-max 0.25"; I=priv_inflight=1;; v3) X="--std-max 0.25 --base"; I=priv_inflight=1;;
  v4) X="--std-max 0.05 --base"; I=priv_inflight=1; W="heading_far=5.0 track_lin_fine=0.0";;
  v5) X="--std-max 0.25 --fresh-actor --sat-w 1.0"; I=priv_inflight=1;; esac
# v5 = v2 with a new actor (open loop at the start, no Kalman law) and a penalty on mean actions past the clip, where v2 was stuck.
from=runs/teacher12/model_02400.pt; [ -s $o/last.pt ] && from=$o/last.pt
docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v16/train_teacher.py --backend cuda --dt 0.005 --n-envs $ne --action-scale 10 --reward heading=1.0 position_far=5.0 action_rate=-0.3 $W --pos-err-max 1.0 --ref-jump 0.5 --rolling 1e-4 2e-3 --rolling-per-env --patch-rate 0.15 --push-rate 0.1 --clean-prob 0.2 $X --resume $from --iters $((2401 + it)) --save-every 50 --out $o "$@" --env robot_chain=1 motor_kv=40 $I 2>&1 | grep --line-buffered -v -i warn >> $o/stdout.txt
echo "[$(date "+%F %T")] $v $(tail -1 $o/stdout.txt | cut -c1-200)"
