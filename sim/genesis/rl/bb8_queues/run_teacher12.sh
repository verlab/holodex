# 2026-12-20 (code sim/genesis/rl_v7), starts by itself after NIGHT23DONE: teacher12 = teacher10 fine-tuned 600 iterations
# on the recalibrated floor (robot_chain=1 motor_kv=40, rolling 1e-4..2e-3, as kf4 and the students), then evaluated against
# kf4 on the lab course. A student is only worth distilling from it if it beats kf4. usage: run_teacher12.sh [smoke]
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
R=runs; NE=2048; IT=2401; TN=8192
[ "$1" = smoke ] && { R=runs/smoke_t12; NE=256; IT=1803; TN=512; }
mkdir -p $R
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v7"
say() { echo "[$(date "+%F %T")] $*"; }
if [ "$1" != smoke ]; then say waiting; until grep -q NIGHT23DONE night23.log; do tmux has-session -t night23 2>/dev/null || { sleep 5; grep -q NIGHT23DONE night23.log || say "night23 ended without NIGHT23DONE, going on"; break; }; sleep 30; done; fi
say start
o=$R/teacher12; mkdir -p $o; last=$(printf "%s/model_%05d.pt" $o $((IT-1)))
for try in 1 2 3; do [ -f $last ] && break
  from=runs/teacher10/model_01800.pt; [ -s $o/last.pt ] && from=$o/last.pt
  $D/train_teacher.py --backend cuda --dt 0.005 --n-envs $TN --action-scale 10 --reward heading=1.0 position_far=5.0 action_rate=-0.3 --pos-err-max 1.0 --ref-jump 0.5 --rolling 1e-4 2e-3 --rolling-per-env --patch-rate 0.15 --push-rate 0.1 --clean-prob 0.2 --env robot_chain=1 motor_kv=40 --resume $from --iters $IT --save-every 50 --out $o 2>&1 | grep --line-buffered -v -i warn >> $o/stdout.txt
done
say "teacher12 $(tail -1 $o/log.csv)"
B="--env robot_chain=1 motor_kv=40 imu_age=0.005,0.015 motor_delay=3,4 roller_rolling_friction=5e-4,5e-4 imu_batch_p=0"
LV=clean,nominal,mid_slip,patch,push,moving_obj; [ "$1" = smoke ] && LV=nominal
[ -f $last ] || last=$o/last.pt
for t in runs/teacher10/model_01800.pt $last; do x=eval_t12_$(basename $(dirname $t))
  mkdir -p $R/$x; $D/odom_stress.py --policies-only --n-envs $NE --teacher $t --out $R/$x/r.pt --seed-base 48 --scen lab_square,lab_spin --levels $LV --policy kf4:ctl@runs/classical/kf4.pt $B 2>&1 | grep --line-buffered -E "RES|Error|File|Traceback|DONE" > $R/$x.txt
  say "$x $(tail -1 $R/$x.txt)"; done
echo TEACHER12DONE
