# 2026-12-16: CPU smoke of teacher11 (rl_t11): teacher10 expanded with the wrench priv + lab disturbances, eval, finetune.
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
D="docker run --rm -v $PWD:/work -v /draft-nvme/alls/holodex/runs:/old:ro -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_t11"
E="tug_rate=0.1 tug_f=5,25 tug_s=0.5,3 drag_c=0,15 weak_wheel_p=0.15 push_v=0.05,0.35 push_w=1.0 patch_s=0.3,3 patch_factor=0.05,0.4 payload_kg=0,3 friction_surface=0.2,1.2 priv_wrench=1"
o=runs/smoke_t11; mkdir -p $o
$D/train_teacher.py --backend cpu --dt 0.005 --n-envs 64 --steps 8 --action-scale 10 --reward heading=1.0 position_far=5.0 action_rate=-0.3 --pos-err-max 1.0 --ref-jump 0.5 --rolling 1e-4 7e-3 --rolling-per-env --patch-rate 0.15 --push-rate 0.1 --clean-prob 0.2 --env $E --resume runs/teacher10/model_01800.pt --iters 1803 --save-every 1 --out $o 2>&1 | grep -v -i warn | tail -6
echo "TT_EXIT=$?"; ls $o
python3 - <<'PY' 2>/dev/null || docker run --rm -v $PWD:/work -w /work holodex-rl python -c "import torch; c=torch.load('runs/smoke_t11/last.pt',map_location='cpu'); print('n_in', c['n_in'], 'priv_wrench', c.get('priv_wrench'), 'iter', c['iter'])"
PY
$D/odom_stress.py --backend cpu --policies-only --levels nominal,rope --n-envs 32 --teacher $o/last.pt --policy kf:ctl@runs/classical/kf.pt --seed-base 41 --out runs/smoke_t11_eval/r.pt 2>&1 | grep -E "RES|Error|File|rror" | tail -8
mkdir -p runs/smoke_t11_ft
$D/finetune_student.py --backend cpu --n-envs 32 --steps 8 --iters 2 --critic-iters 1 --part 64 --residual --init runs/s13/last.pt --teacher $o/last.pt --drop-vibration --gz-noise 0.1 --patch-rate 0.15 --push-rate 0.1 --clean-prob 0.2 --env tug_rate=0.1 drag_c=0,15 --ref-jump 0 --pos-err-max 3.0 --out runs/smoke_t11_ft 2>&1 | grep -v -i warn | tail -4
echo "FT_EXIT=$?"
echo SMOKET11DONE
