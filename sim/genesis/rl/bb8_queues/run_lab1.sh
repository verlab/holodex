#!/bin/bash
# 2026-12-21 (code sim/genesis/rl_v9): predictions for the lab day (docs/protocolo_lab.md), evaluation only. Starts by itself
# after NIGHT24DONE. Robot chain of real_replay.py, motor delay 3 and 4 steps (robot ~3.4), OptiTrack-like odometry, two draws.
# s24 = s23's recipe + delays (on kf2); s25 = s24 + penalty on wheel motion, the one that goes to the robot. usage: run_lab1.sh [smoke]
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
R=runs/lab1; PER=80; S="51 52"; L=3
[ "$1" = smoke ] && { R=runs/smoke_lab1; PER=4; S=51; L=1; }
mkdir -p $R
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v9/real_replay.py"
say() { echo "[$(date "+%F %T")] $*"; }
P="--kf runs/classical/kf4.pt --student s23:runs/s23/last.pt --student s24:runs/s24/last.pt --student s25:runs/s25/last.pt --robot-only --delays 3,4 --per $PER"
rr() { o=$1; shift; grep -q REALREPLAYDONE $R/$o.txt 2>/dev/null && return; $D $P --out $R/$o.pt "$@" --env motor_kv=40 roller_rolling_friction=5e-4,5e-4 2>&1 | grep --line-buffered -E "^SIM|^EFF|DONE|Error|File|assert" > $R/$o.txt; say "$o $(tail -1 $R/$o.txt | cut -c1-80)"; }
if [ "$1" != smoke ]; then say waiting; until grep -q NIGHT24DONE night24.log; do tmux has-session -t night24 2>/dev/null || { sleep 5; grep -q NIGHT24DONE night24.log || say "night24 ended without NIGHT24DONE, going on"; break; }; sleep 30; done; fi
say start
FL=clean,rr0.0005,rr0.001,rr0.002,rr0.003,rr0.004,rr0.005
[ "$1" = smoke ] && FL=rr0.004
for s in $S; do
  [ "$1" = smoke ] || rr A_delay_$s --seed $s --laps $L --levels clean,rr0.0005                       # block A: IMU at once / in packets
  rr B_floor_$s --seed $s --laps 1 --rest 4 --imu fresh --levels $FL                                 # block B: roller friction sweep
  rr C_bias_$s --seed $s --laps 1 --rest 4 --imu fresh --levels rr0.0005 --odom obj_v=0.05            # block C: false drift 5 cm/s
  [ "$1" = smoke ] || rr D_load_$s --seed $s --laps 1 --rest 4 --imu fresh --levels side_load,soap     # block D: 3-4 kg on one side; soap
done
echo LAB1DONE
