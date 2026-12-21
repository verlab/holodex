# 2026-12-16: CPU smoke of --res-l2-calm (rl_s20 code) while s19 uses the GPU.
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
D="docker run --rm -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_s20"
T=runs/teacher10/model_01800.pt; V="--drop-vibration --gz-noise 0.1 --cmd-hold 0.5 --cmd-full 0.4"; W="--reward heading=1.0 position_far=5.0 action_rate=-0.3"
E="tug_rate=0.1 tug_f=5,25 tug_s=0.5,3 drag_c=0,15 weak_wheel_p=0.15 push_v=0.05,0.35 push_w=1.0 patch_s=0.3,3 patch_factor=0.05,0.4 payload_kg=0,3 friction_surface=0.2,1.2"
mkdir -p runs/smoke_s20
$D/finetune_student.py --backend cpu --n-envs 64 --steps 32 --iters 3 --critic-iters 1 --part 64 --residual --res-l2 1.0 --res-l2-calm --init runs/s13/last.pt --teacher $T $W $V --patch-rate 0.15 --push-rate 0.1 --clean-prob 0.2 --env $E --ref-jump 0 --pos-err-max 3.0 --out runs/smoke_s20 2>&1 | grep -v -i warn | tail -15
echo "FT_EXIT=$? rows=$(wc -l < runs/smoke_s20/log.csv)"; cat runs/smoke_s20/log.csv
echo SMOKES20DONE
