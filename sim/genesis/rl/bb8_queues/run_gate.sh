# 2026-12-19 step 2: does the recalibrated floor (motor_kv 40, rolling 0 / 5e-4) reproduce the squares of the robot?
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v5"
$D/real_replay.py --kf runs/classical/kf.pt --student s23:runs/s23/last.pt --levels clean,low_slip --env motor_kv=40 --out runs/gate_floor/r.pt 2>&1 | grep --line-buffered -E "^SIM|^LINK|DONE|Error|File|assert" > runs/gate_floor.txt &
# smoke of the new OSC line and of the new settings in tuner and evaluation
$D/odom_stress.py --policies-only --n-envs 64 --teacher runs/teacher10/model_01800.pt --scen lab_spin --levels nominal --policy kf2:ctl@runs/classical/kf2.pt --policy s25:runs/s25/last.pt --env robot_chain=1 motor_kv=40 roller_rolling_friction=5e-4,5e-4 --out runs/smoke_v5/r.pt 2>&1 | grep -E "RES|PATH|OSC|Error|File|DONE" > runs/smoke_v5.txt
echo SMOKEDONE; wait; echo GATEDONE
