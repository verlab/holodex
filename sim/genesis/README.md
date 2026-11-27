# HoloDex — Genesis

`lab_scene.py` builds a textured lab (procedural PBR textures, shadows, reflections).
`demo.py` loads `description/holodex_description/mjcf/holodex.xml` in Genesis: scripted demo with a cinematic follow camera and the onboard
Orbbec RGB/depth (`--record`, `--renderer raytracer` on NVIDIA), interactive viewer (`--viewer`) and batched random-command rollouts (`--parallel --n-envs N`).

Tutorial: [docs/sim_genesis.md](../../docs/sim_genesis.md)
