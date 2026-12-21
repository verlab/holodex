# 2026-12-19 step 1: yaw_scale against the re-tuned Kalman (missing in eval_n19), same conditions as night19
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
D="docker run --rm --gpus all -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v4"
POL="--policy kf:ctl@runs/classical/kf.pt --policy kf2:ctl@runs/classical/kf2.pt --policy s23:runs/s23/last.pt --policy s24:runs/s24/last.pt --policy s25:runs/s25/last.pt"
ROBOT="--env robot_chain=1 imu_batch_p=0 imu_age=0.005,0.015 motor_delay=3,5"
ev() { out=$1; shift; mkdir -p runs/$out; $D/odom_stress.py --policies-only --n-envs 2048 --teacher runs/teacher10/model_01800.pt --seed-base 44 --out runs/$out/r.pt "$@" 2>&1 | grep --line-buffered -E "RES|PATH|Error|File|Traceback|DONE" > runs/$out.txt; echo "[$(date "+%F %T")] $out $(tail -1 runs/$out.txt)"; }
ev eval_yaw_lab --scen lab_square,lab_spin --levels yaw_scale $POL $ROBOT
ev eval_yaw --levels yaw_scale $POL $ROBOT
echo DAY19ADONE
