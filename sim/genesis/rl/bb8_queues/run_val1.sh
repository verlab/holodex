. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
docker run --rm --gpus all -v $PWD:/work -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_val1/real_replay.py \
  --kf runs/classical/kf.pt --student s23:runs/s23/last.pt --levels clean,nominal,low_slip --out runs/real_replay/r.pt 2>&1 | grep --line-buffered -E "^SIM|DONE|Error|error|File|assert" > runs/real_replay.txt
echo "[$(date "+%F %T")] exit $(tail -1 runs/real_replay.txt | cut -c1-60)"
