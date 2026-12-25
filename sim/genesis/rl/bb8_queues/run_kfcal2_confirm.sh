#!/bin/bash
# 2026-12-25: repeats on new draws the only filter that passed in kfcal2 (kf4 + floor calibration, 18 s maneuver). Same criterion.
# kf4c5 / kf4c20: calibrated on floor 5e-4 / 2e-3 whatever the floor of the run (information only, not part of the criterion).
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
R=runs/kfcal2; F=runs/classical/kf4.pt
E="robot_chain=1 motor_kv=40 imu_age=0.005,0.015 motor_delay=3,4 roller_rolling_friction=5e-4,5e-4 imu_batch_p=0 gyro_scale=0.997,1.003"
for s in 65 66; do o=$R/ev_$s; mkdir -p $o
  grep -q ODOMSTRESS2DONE $o.txt 2>/dev/null || docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v13/odom_stress.py --policies-only --batch --n-envs 7200 --out $o/r.pt --seed-base $s --levels clean,nominal,fl1,mid_slip,fl25,fl4,hi_slip,moving_obj,person,blind --cal-spec 6,1,0.003,1 --policy kf4:ctl@$F --policy kf4c:ctl@$F+cal --policy kf4c5:ctl@$F+cal5e-4 --policy kf4c20:ctl@$F+cal2e-3 --env $E 2>&1 | grep --line-buffered -E "RES|PATH|OSC|CAL|Error|File|Traceback|DONE" > $o.txt
  echo "[$(date "+%F %T")] $o $(tail -1 $o.txt | cut -c1-90)"; done
echo CONFIRMDONE
