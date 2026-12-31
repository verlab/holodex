#!/bin/bash
# 2026-12-31 (rl_v17 + blind_diag.py): why the policies end far from the goal without odometry. usage: run_blind.sh SEED ; SMOKE=1: tiny
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
R=runs/blind; N=4560; LV=blind,blind_mid,late; [ -n "$SMOKE" ] && { R=runs/smoke_blind; N=1520; LV=late; }; mkdir -p $R; C=runs/classical; P=""
for x in kf4:$C/kf4 kf2:$C/kf2 kf:$C/kf kfpw:runs/n1230/kfpw_0; do P="$P --ctl $x.pt"; done
for x in s28 s23 s24 s25 s26 s26b s26c; do P="$P --student $x:runs/$x/last.pt"; done; P="$P --student s23b:runs/s23_seed2/last.pt --student s23c:runs/s23_seed3/last.pt"
for x in s25 s23; do for m in rot trans off; do P="$P --student $x@$m:runs/$x/last.pt"; done; done
docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v17/blind_diag.py $P --n-envs $N --levels $LV --seed $1 --out $R/r_$1.pt \
  --env robot_chain=1 motor_kv=40 imu_age=0.005,0.015 motor_delay=3,4 roller_rolling_friction=5e-4,5e-4 imu_batch_p=0 gyro_scale=0.997,1.003 2>&1 | grep --line-buffered -E "^BLIND|Error|File|line|assert|Traceback" > $R/r_$1.txt
echo "[$(date "+%F %T")] $R/r_$1 $(tail -1 $R/r_$1.txt | cut -c1-120)"
