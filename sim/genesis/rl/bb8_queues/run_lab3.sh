#!/bin/bash
# 2027-01-01 (code rl_v18 = rl_v10 + --blind and the muX levels of real_replay.py), evaluation only, same draws, delays and IMU as
# gyrocal/kfcal/resf_g. BL_* = lab course with no odometry at all; MU_* = soapy tarp at fixed friction coefficients (the real one
# is not known: the floor gauge places it), plus "soap" to check that the old numbers repeat. usage: [SEEDS=51] run_lab3.sh blind|mu [smoke]
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
R=runs/lab3; PER=80; S="${SEEDS:-51 52 53}"; [ "$2" = smoke ] && { R=runs/smoke_lab3; PER=4; S=51; }
mkdir -p $R; C=runs/classical; ST="--student s23:runs/s23/last.pt --student s25:runs/s25/last.pt"
rr() { o=$1; k=$2; shift 2; grep -q REALREPLAYDONE $R/$o.txt 2>/dev/null && return
  docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v18/real_replay.py --kf $C/$k.pt --robot-only --delays 3,4 --per $PER --out $R/$o.pt "$@" --laps 1 --rest 4 --imu fresh --env motor_kv=40 roller_rolling_friction=5e-4,5e-4 gyro_scale=0.997,1.003 2>&1 | grep --line-buffered -E "^SIM|^EFF|DONE|Error|File|assert" > $R/$o.txt
  echo "[$(date "+%F %T")] $o $(tail -1 $R/$o.txt | cut -c1-80)"; }
MU=soap,mu0.04,mu0.06,mu0.08,mu0.12,mu0.18,mu0.25,mu0.35; [ "$2" = smoke ] && MU=mu0.06
for s in $S; do
  [ "$1" = blind ] && { rr BL_kf4_$s kf4 --seed $s --blind --levels rr0.0005 $ST --student s28:runs/s28/last.pt
    rr BL_kf2_$s kf2 --seed $s --blind --levels rr0.0005; rr BL_kf0_$s kf --seed $s --blind --levels rr0.0005; }
  [ "$1" = mu ] && { rr MU_kf4_$s kf4 --seed $s --levels $MU $ST; rr MU_kf2_$s kf2 --seed $s --levels $MU; }
done
echo LAB3DONE $1
