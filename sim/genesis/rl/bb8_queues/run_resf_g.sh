#!/bin/bash
# 2026-12-28 (code rl_v10, as gyrocal): RES-F (s28) added to the predictions of blocks G and C. Same seeds and arguments as run_gyrocal.sh
# "cal"; s28 is one more controller in the batch, the others are run again to check that they repeat. Evaluation only. usage: run_resf_g.sh [smoke]
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
R=runs/resf_g; PER=80; S="${SEEDS:-51 52 53}"; [ "$1" = smoke ] && { R=runs/smoke_resf_g; PER=4; S=51; }
mkdir -p $R
P="--kf runs/classical/kf4.pt --student s23:runs/s23/last.pt --student s24:runs/s24/last.pt --student s25:runs/s25/last.pt --student s28:runs/s28/last.pt --robot-only --delays 3,4 --per $PER"
rr() { o=$1; shift; grep -q REALREPLAYDONE $R/$o.txt 2>/dev/null && return
  docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v10/real_replay.py $P --out $R/$o.pt "$@" --laps 1 --rest 4 --imu fresh --env motor_kv=40 roller_rolling_friction=5e-4,5e-4 gyro_scale=0.997,1.003 2>&1 | grep --line-buffered -E "^SIM|^EFF|DONE|Error|File|assert" > $R/$o.txt
  echo "[$(date "+%F %T")] $o $(tail -1 $R/$o.txt | cut -c1-80)"; }
for s in $S; do
  for g in gicp_v2 gicp_v3; do rr G_${g}_$s --seed $s --levels clean,rr0.0005 --gicp $g; [ "$1" = smoke ] && break; done
  [ "$1" = smoke ] || rr C_bias_$s --seed $s --levels rr0.0005 --odom obj_v=0.05
done
echo RESFGDONE
