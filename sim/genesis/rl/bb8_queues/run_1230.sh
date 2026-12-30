#!/bin/bash
# 2026-12-30 (code sim/genesis/rl_v17 = rl_v16 + classical.py --metric path). Criteria in docs/rl_experiments.md 2026-12-30 (tarde).
# tune K SEED: Kalman tuned for the path error with the disturbances the policies trained with; K = n (floors of kf4) or w (floors of kf2)
# delay SEED: yaw oscillation, motor delays 0-8 (20 d + 19 ms), batched and immediate IMU; s23h = s23 with its correction halved
# table SEED: every controller on the same draws (Table II), after the four tunes; of the two searches, the one the tuner scores best
# usage: run_1230.sh tune|delay|table ...   SMOKE=1: tiny
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
R=runs/n1230; C=runs/classical; NE=4608; PER=80; L=3; LV=clean,nominal,mid_slip,patch,push,blind,spin_silent,yaw_scale,person,moving_obj; FL=clean,rr0.0005; DS="0,1,2,3,4 5,6,7,8"; TUNE=
[ -n "$SMOKE" ] && { R=runs/smoke_n1230; PER=2; L=1; LV=nominal; FL=rr0.0005; DS="3 8"; TUNE="--gens 1 --sets 8 --n-envs 1024 --seconds 2"; }
mkdir -p $R
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python"
S=sim/genesis/rl_v17
say() { echo "[$(date "+%F %T")] $*"; }
case $1 in
tune) h=2e-3; i=$C/kf4.pt; [ $2 = w ] && { h=7e-3; i=$C/kf2.pt; }; o=$R/kfp$2_$3
  [ -f $o.pt ] || $D $S/classical.py --kind kf --metric path --init $i --odom-mix-v 4 --rolling 1e-4 $h --seed $3 --env robot_chain=1 motor_kv=40 patch_rate=0.15 push_rate=0.1 clean_prob=0.2 $TUNE --out $o.pt > $o.txt 2>&1
  say "$o $(tail -1 $o.txt | cut -c1-90)";;
delay) [ -f $R/s23h.pt ] || $D -c "import torch; c=torch.load('runs/s23/last.pt',map_location='cpu'); assert c['residual']; [c['model'][k].mul_(0.5) for k in ('head.2.weight','head.2.bias')]; torch.save(c,'$R/s23h.pt')"
  for ds in $DS; do o=$R/delay_$2_d${ds%%,*}                 # two groups: all delays at once do not fit in 16 GB
  grep -q REALREPLAYDONE $o.txt 2>/dev/null || $D $S/real_replay.py --kf $C/kf.pt --student s23:runs/s23/last.pt --student s23h:$R/s23h.pt --student s25:runs/s25/last.pt --student s28:runs/s28/last.pt --robot-only --delays $ds --per $PER --laps $L --levels $FL --seed $2 --out $o.pt \
    --env motor_kv=40 roller_rolling_friction=5e-4,5e-4 gyro_scale=0.997,1.003 2>&1 | grep --line-buffered -E "^SIM|^EFF|DONE|Error|File|assert" > $o.txt
  say "$o $(tail -1 $o.txt | cut -c1-90)"; done;;
table) o=$R/table_$2; mkdir -p $o
  best() { for k in 0 1; do echo "$(sed -n 's/^CEM kf done, candidate [0-9]* J \([0-9.]*\).*/\1/p' $R/kfp$1_$k.txt) $R/kfp$1_$k.pt"; done | sort -g | head -1 | cut -d' ' -f2; }
  P=""; for x in pid4:$C/pid4 kf:$C/kf kf2:$C/kf2 kfw:runs/whys23/kfw kf4:$C/kf4 m2:runs/rhi/m2; do P="$P --policy ${x%%:*}:ctl@${x#*:}.pt"; done
  P="$P --policy kfpn:ctl@$(best n) --policy kfpw:ctl@$(best w) --policy s23b:runs/s23_seed2/last.pt --policy s23c:runs/s23_seed3/last.pt"
  for x in s23 s24 s25 s26 s26b s26c s28; do P="$P --policy $x:runs/$x/last.pt"; done
  grep -q ODOMSTRESS2DONE $o.txt 2>/dev/null || $D $S/odom_stress.py --policies-only --batch --n-envs $NE --out $o/r.pt --seed-base $2 --scen lab_square,lab_spin --levels $LV $P \
    --env robot_chain=1 motor_kv=40 imu_age=0.005,0.015 motor_delay=3,4 roller_rolling_friction=5e-4,5e-4 imu_batch_p=0 gyro_scale=0.997,1.003 2>&1 | grep --line-buffered -E "RES|PATH|OSC|Error|File|Traceback|DONE" > $o.txt
  say "$o $(best n) $(best w) $(tail -1 $o.txt | cut -c1-90)";;
esac
