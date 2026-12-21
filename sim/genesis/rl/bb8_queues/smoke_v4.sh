. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt; mkdir -p runs/smoke_v4
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v4"
T=runs/teacher10/model_01800.pt
ev() { o=$1; shift; $D/odom_stress.py --policies-only --n-envs 512 --teacher $T --seed-base 43 --out runs/smoke_v4/$o.pt --scen lab_square --levels clean --policy kf:ctl@runs/classical/kf.pt --policy s23:runs/s23/last.pt "$@" > runs/smoke_v4/$o.txt 2>&1; }
ev off & ev batch5 --env robot_chain=1 imu_batch_p=1 motor_delay=5,5 & ev fresh4 --env robot_chain=1 imu_batch_p=0 imu_age=0.01,0.0101 motor_delay=4,4 & wait
$D/classical.py --kind kf --n-envs 1152 --sets 16 --gens 1 --init runs/classical/kf.pt --env robot_chain=1 --out runs/smoke_v4/kf.pt > runs/smoke_v4/cem.txt 2>&1 &
$D/finetune_student.py --residual --init runs/s13/last.pt --teacher $T --iters 8 --n-envs 1024 --kf runs/classical/kf.pt --ref-jump 0 --pos-err-max 3.0 --odom-mix-v 3 --drop-vibration --gz-noise 0.1 --env robot_chain=1 --out runs/smoke_v4/ft > runs/smoke_v4/ft.txt 2>&1 &
wait; for o in off batch5 fresh4; do echo "== $o"; grep -E "^RES|^PATH|Error|Traceback" runs/smoke_v4/$o.txt; done
echo == cem; grep -E "CEM|GAINS|Error" runs/smoke_v4/cem.txt; echo == ft; grep -E "^it|Error|Traceback" runs/smoke_v4/ft.txt
