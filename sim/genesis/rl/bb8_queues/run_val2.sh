. /draft-nvme/alls/docker-env.sh; cd /draft-nvme/alls/adapt
docker run --rm --gpus all -v $PWD:/work -v /draft-nvme/alls/cache:/root/.cache -w /work holodex-rl python sim/genesis/rl_val2/real_replay.py \
  --kf runs/classical/kf.pt --student s23:runs/s23/last.pt --levels $2 --per $1 --laps $3 --out runs/real_replay2/r$4.pt 2>&1 | grep --line-buffered -E "^SIM|^LINK|DONE|Error|error|File|assert" > runs/real_replay2$4.txt
echo "[$(date "+%F %T")] exit $(tail -1 runs/real_replay2$4.txt | cut -c1-60)"
