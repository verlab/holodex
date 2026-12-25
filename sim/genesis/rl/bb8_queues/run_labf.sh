#!/bin/bash
# 2026-12-25: predictions for the optional block F (docs/protocolo_lab.md): kf4 without floor calibration, calibrated on the
# floor of the run, and on another floor (5e-4 / 2e-3), on the lab courses. Evaluation only, code rl_v14. usage: run_labf.sh SEED N_ENVS OUT
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
F=runs/classical/kf4.pt; o=$3; mkdir -p $o
E="robot_chain=1 motor_kv=40 imu_age=0.005,0.015 motor_delay=3,4 roller_rolling_friction=5e-4,5e-4 imu_batch_p=0 gyro_scale=0.997,1.003"
docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v14/odom_stress.py --policies-only --batch --n-envs $2 --out $o/r_$1.pt --seed-base $1 --scen lab_square,lab_strafe --levels ${4:-nominal,mid_slip,fl25} --cal-spec 6,1,0.003,1 --policy kf4:ctl@$F --policy kf4c:ctl@$F+cal --policy kf4c5:ctl@$F+cal5e-4 --policy kf4c20:ctl@$F+cal2e-3 --env $E 2>&1 | grep --line-buffered -E "RES|PATH|CAL|Error|File|Traceback|DONE" > $o/ev_$1.txt
echo "[$(date "+%F %T")] $1 $(tail -1 $o/ev_$1.txt | cut -c1-90)"
