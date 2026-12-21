. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
D="docker run --rm --gpus all -v $PWD:/work -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v4/floor_calib.py"
echo "== dt 0.002, motor of the env"; $D 2>&1 | grep -E "FLOOR|Error|File|assert"
echo "== stiff motor kv 40"; $D --kv 40 --damping 0,2e-4 --floss 1e-4 2>&1 | grep -E "FLOOR|Error|File|assert"
echo "== dt 0.001"; $D --dt 0.001 --damping 0,2e-4 --floss 1e-4 --friction 0.8 2>&1 | grep -E "FLOOR|Error|File|assert"
echo FLOOR1DONE
