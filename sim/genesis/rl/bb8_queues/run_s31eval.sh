#!/bin/bash
# 2026-12-28 (code rl_v16): the student on the new teacher (s31, run_stnew.sh) against s28 (same recipe, old teacher) and kf4; protocol of
# run_paper1.sh (ten conditions), new draws 61/62. s31d: s31 before PPO, imitation only. usage: run_s31eval.sh SEED [LEVELS N_ENVS OUTDIR]
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
s=$1; LV=${2:-clean,nominal,mid_slip,patch,push,blind,spin_silent,yaw_scale,person,moving_obj}; NE=${3:-2048}; R=${4:-runs/s31eval}; mkdir -p $R
grep -q ODOMSTRESS2DONE $R/lab_$s.txt 2>/dev/null || docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v16/odom_stress.py \
  --policies-only --n-envs $NE --teacher runs/t13_v5/model_02700.pt --out $R/lab_$s.pt --seed-base $s --scen lab_square,lab_spin --levels $LV \
  --policy kf4:ctl@runs/classical/kf4.pt --policy s23:runs/s23/last.pt --policy s28:runs/s28/last.pt --policy s31:${S31:-runs/s31/last.pt} --policy s31d:runs/s31_dist/last.pt \
  --env robot_chain=1 motor_kv=40 imu_age=0.005,0.015 motor_delay=3,4 roller_rolling_friction=5e-4,5e-4 imu_batch_p=0 $EXTRA 2>&1 | grep --line-buffered -E "RES|PATH|OSC|Error|File|Traceback|DONE" > $R/lab_$s.txt
echo "[$(date "+%F %T")] s31eval_$s $(tail -1 $R/lab_$s.txt | cut -c1-80)"
