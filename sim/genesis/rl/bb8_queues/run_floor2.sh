. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt; mkdir -p runs/floor2
r() { n=$1; shift; docker run --rm --gpus all -v $PWD:/work -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_v4/floor_calib.py --rolling 0,5e-4,1e-3,2e-3 --damping 2e-4 --floss 1e-4 --friction 0.4,0.8,1.2,2 "$@" 2>&1 | grep -E "FLOOR|Error|File|assert" > runs/floor2/$n.txt; }
export -f r
# name | options; two at a time
xargs -P 2 -d "\n" -I{} bash -c "r {}" <<L
kv40 --kv 40
kv200 --kv 200
kv200_d99 --kv 200 --sol 0.01,1,0.9,0.99,0.001,0.5,2
kv200_dd99 --kv 200 --sol 0.01,1,0.99,0.999,0.001,0.5,2
kv200_tc4 --kv 200 --sol 0.004,1,0.9,0.95,0.001,0.5,2
kv40_dt5 --kv 40 --dt 0.005
kv200_dt5 --kv 200 --dt 0.005
kv200_dt5_dd99 --kv 200 --dt 0.005 --sol 0.01,1,0.99,0.999,0.001,0.5,2
L
echo FLOOR2DONE
