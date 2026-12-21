Filas de experimentos rodadas no bb8 (`/draft-nvme/alls/adapt`, docker rootless; `source /draft-nvme/alls/docker-env.sh` antes).
Cada `run_*.sh` é a receita exata de uma noite (flags, sementes, ordem); `run_X.sh smoke` roda a versão curta.
Os scripts chamam o código copiado em `sim/genesis/rl_vN` no bb8 (cópias deste diretório). Resultados e análise: `docs/rl_experiments.md`.
