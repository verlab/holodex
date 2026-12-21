# 2026-12-21 (code sim/genesis/rl_v8): adaptation of the filters. Classical adaptive Kalman (akfc, tuned like kf4),
# kf4 / akf1 / akfc on robots outside every training range, hybrid trained on randomly mis-tuned filters (akf2, --detune),
# then everything on mis-tuned filters. usage: run_night24.sh [smoke]
. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
R=runs; NE=2048; C=runs/classical; CR=$C; AN=4096; IT=300; SEC=10; TUNE=""
[ "$1" = smoke ] && { R=runs/smoke_n24; CR=$R; NE=256; AN=256; IT=2; SEC=2; TUNE="--gens 1 --sets 8 --n-envs 1024 --seconds 2"; }
mkdir -p $R
D="docker run --rm --gpus all -e PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True -v $PWD:/work -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v8"
FLOOR="robot_chain=1 motor_kv=40"
say() { echo "[$(date "+%F %T")] $*"; }
ev() { out=$1; shift; grep -q ODOMSTRESS2DONE $R/$out.txt 2>/dev/null && return; mkdir -p $R/$out; $D/odom_stress.py --policies-only --n-envs $NE --teacher runs/teacher10/model_01800.pt --out $R/$out/r.pt "$@" 2>&1 | grep --line-buffered -E "RES|PATH|OSC|Error|File|Traceback|DONE" > $R/$out.txt; say "$out $(tail -1 $R/$out.txt)"; }
akf() { o=$R/$1; shift; grep -q AKFDONE $o.txt 2>/dev/null || $D/hybrid_kf.py --kf $C/kf4.pt --odom-mix-v 4 --rolling 1e-4 2e-3 --env $FLOOR --n-envs $AN --iters $IT --seconds $SEC --out $o.pt "$@" > $o.txt 2>&1; say "$o $(grep "AKF eval" $o.txt | tail -1) $(tail -1 $o.txt)"; }
det() { $D/hybrid_kf.py detune "$@" | tail -1; }
B="--scen lab_square,lab_spin --env $FLOOR imu_age=0.005,0.015 motor_delay=3,4 roller_rolling_friction=5e-4,5e-4 imu_batch_p=0"
LS=nominal,moving_obj,mid_slip,gicp_noisy,gicp_slow,hi_slip,late_imu,late_motor,gyro_off,shift_all
LD=clean,nominal,mid_slip,patch,moving_obj,shift_all
[ "$1" = smoke ] && { LS=nominal,shift_all; LD=nominal; }
say start
# 1. classical adaptive Kalman, tuned exactly like kf4 (from kf4, same robots and faults)
[ -f $CR/akfc.pt ] || $D/classical.py --kind akfc --init $C/kf4.pt --odom-mix-v 4 --rolling 1e-4 2e-3 --env $FLOOR $TUNE --out $CR/akfc.pt > $CR/akfc.txt 2>&1
say "akfc $(tail -1 $CR/akfc.txt)"
POL="--policy kf4:ctl@$C/kf4.pt --policy akf1:ctl@runs/akf1.pt --policy akfc:ctl@$CR/akfc.pt"
# 2. robots outside every range, tuned filters
ev eval_n24_shift --seed-base 48 --levels $LS $POL $B
# 3. hybrid on randomly mis-tuned filters: every noise x1/4..4, slip priors x e^+-0.15
akf akf2 --seed 0 --detune 4 --detune-slip 0.15
POL="$POL --policy akf2:ctl@$R/akf2.pt"
ev eval_n24_shift2 --seed-base 48 --levels $LS $POL $B
# 4. the same filters mis-tuned on purpose: rhi = trusts GICP 4x too little and the model 4x too much; rlo = the opposite
for m in "rhi --r 4 --q 0.25" "rlo --r 0.25 --q 4"; do
  set -- $m; t=$1; shift; P=""
  for c in kf4:$C/kf4.pt akfc:$CR/akfc.pt akf1:runs/akf1.pt akf2:$R/akf2.pt; do
    det ${c#*:} $R/${c%%:*}_$t.pt "$@"; P="$P --policy ${c%%:*}_$t:ctl@$R/${c%%:*}_$t.pt"; done
  ev eval_n24_detune_$t --seed-base 48 --levels $LD $P --policy kf4:ctl@$C/kf4.pt $B
done
# 5. second seed of the mis-tuned hybrid, and its mis-tuned evaluation
akf akf2b --seed 1 --detune 4 --detune-slip 0.15
for m in "rhi --r 4 --q 0.25" "rlo --r 0.25 --q 4"; do
  set -- $m; t=$1; shift; det $R/akf2b.pt $R/akf2b_$t.pt "$@"
  ev eval_n24_detune_${t}_b --seed-base 48 --levels $LD --policy kf4_$t:ctl@$R/kf4_$t.pt --policy akf2b_$t:ctl@$R/akf2b_$t.pt --policy akf2b:ctl@$R/akf2b.pt $B
done
echo NIGHT24DONE
