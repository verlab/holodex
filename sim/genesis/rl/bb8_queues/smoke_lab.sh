# 2026-12-15: CPU smoke of the lab disturbances (rl_lab code), no GPU while the s17/s18 queue runs.
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
D="docker run --rm -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_lab"
T=runs/teacher10/model_01800.pt; V="--drop-vibration --gz-noise 0.1 --cmd-hold 0.5 --cmd-full 0.4"; W="--reward heading=1.0 position_far=5.0 action_rate=-0.3"
E="tug_rate=0.5 tug_f=5,30 drag_c=0,20 weak_wheel_p=0.5 push_v=0.05,0.35 push_w=1.0 patch_s=0.3,3 patch_factor=0.05,0.4 payload_kg=0,3 friction_surface=0.2,1.2"
mkdir -p runs/smoke_lab_ft
$D/finetune_student.py --backend cpu --n-envs 32 --steps 8 --iters 3 --critic-iters 1 --part 64 --residual --res-l2 0.3 --init runs/s13/last.pt --teacher $T $W $V --patch-rate 0.15 --push-rate 0.1 --clean-prob 0.2 --env $E --ref-jump 0 --pos-err-max 3.0 --out runs/smoke_lab_ft 2>&1 | grep -v -i warn | tail -15
echo "FT_EXIT=$? rows=$(wc -l < runs/smoke_lab_ft/log.csv)"; cat runs/smoke_lab_ft/log.csv
$D/odom_stress.py --backend cpu --policies-only --levels nominal,rope,drag,weak_wheel,soap,chaos --n-envs 32 --teacher $T --policy kf:ctl@runs/classical/kf.pt --policy s17:runs/s17/last.pt --seed-base 41 --out runs/smoke_lab_eval/r.pt 2>&1 | grep -E "RES|Error|File|Trace|rror" | tail -30
echo SMOKELABDONE
