#!/bin/bash
# 2026-12-28 (code rl_v15 = rl_v14 + ceiling_probe.py): why does the privileged teacher lose to kf4? Only the motor delay changes; every
# controller on the same robots. teacher9/10 never saw a delay, teacher12 saw 2-6 steps without being told which. "or" = kf4's gains on the true
# pose. own = no robot chain (the world teacher9/10 were trained in). Evaluation only. SEEDS and CONDS split it into parallel parts. usage: run_whyteacher.sh [smoke]
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
R=runs/whyteacher; NE=1792; S="${SEEDS:-71 72}"; C="${CONDS:-own d0 d1 d2 d34 d6}"; [ "$1" = smoke ] && { R=runs/smoke_whyteacher; NE=112; S=71; C=d34; }
mkdir -p $R; K=runs/classical/kf4.pt
for s in $S; do for c in $C; do o=$R/${c}_$s; grep -q ODOMSTRESS2DONE $o.txt 2>/dev/null && continue
  E="robot_chain=1 motor_kv=40 imu_age=0.005,0.015 imu_batch_p=0"
  case $c in own) E="";; d34) E="$E motor_delay=3,4";; *) E="$E motor_delay=${c#d},${c#d}";; esac
  docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v15/ceiling_probe.py \
    --policies-only --n-envs $NE --teacher runs/teacher10/model_01800.pt --policy t9:runs/teacher9/model_01200.pt --policy t12:runs/teacher12/model_02400.pt \
    --policy kf4:ctl@$K --policy "or:ctl@$K#oracle" --policy s23:runs/s23/last.pt --out $o.pt --seed-base $s --scen lab_square,lab_spin --levels nominal,mid_slip \
    --env $E roller_rolling_friction=5e-4,5e-4 gyro_scale=0.997,1.003 2>&1 | grep --line-buffered -E "RES|PATH|OSC|Error|File|Traceback|DONE" > $o.txt
  echo "[$(date "+%F %T")] ${c}_$s $(tail -1 $o.txt | cut -c1-80)"; done; done
echo WHYTEACHERDONE
