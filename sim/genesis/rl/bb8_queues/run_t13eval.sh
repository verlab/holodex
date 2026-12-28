#!/bin/bash
# 2026-12-28 (code rl_v16): teachers on the paper's course with the robot's delay, against kf4 and kf4 on the true pose (or). usage:
# run_t13eval.sh OUT SEED LEVELS N_ENVS "TAG:CKPT TAG:CKPT ..." [env overrides]
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
o=runs/t13eval/$1_$2; mkdir -p runs/t13eval; K=runs/classical/kf4.pt; P=""; for p in $5; do P="$P --policy $p"; done; s=$2; l=$3; n=$4; shift 5
grep -q ODOMSTRESS2DONE $o.txt 2>/dev/null || docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v16/ceiling_probe.py \
  --policies-only --n-envs $n --teacher runs/teacher12/model_02400.pt $P --policy kf4:ctl@$K --policy "or:ctl@$K#oracle" --out $o.pt --seed-base $s --scen lab_square,lab_spin --levels $l \
  --env robot_chain=1 motor_kv=40 imu_age=0.005,0.015 imu_batch_p=0 motor_delay=3,4 roller_rolling_friction=5e-4,5e-4 gyro_scale=0.997,1.003 "$@" 2>&1 | grep --line-buffered -E "RES|PATH|OSC|Error|File|Traceback|DONE" > $o.txt
echo "[$(date "+%F %T")] $o $(tail -1 $o.txt | cut -c1-80)"
