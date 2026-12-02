# Headless CUDA image for teacher/student training. Code is mounted, not baked in:
#   docker build -t holodex-rl sim/genesis/rl
#   docker run --rm --gpus all -v $PWD:/work -v $HOME/.cache-holodex:/root/.cache -w /work holodex-rl \
#     python sim/genesis/rl/train_teacher.py --backend cuda --dt 0.005 --n-envs 4096 --out runs/teacher
FROM python:3.12-slim
RUN apt-get update && apt-get install -y --no-install-recommends libgl1 libegl1 libglib2.0-0 \
 && rm -rf /var/lib/apt/lists/* \
 && cd /usr/lib/x86_64-linux-gnu && ln -s libGL.so.1 libGL.so && ln -s libEGL.so.1 libEGL.so
# no X server: pyglet (imported by genesis) must use EGL
ENV PYGLET_HEADLESS=1
# gs-madrona: Genesis' BatchRenderer (depth for student D). genesis-world 1.5.0 already requires it on Linux x86_64;
# pinned so a missing wheel fails the build, not the run. onnx/onnxruntime: export_motion.py.
RUN pip install --no-cache-dir torch --index-url https://download.pytorch.org/whl/cu128 \
 && pip install --no-cache-dir genesis-world==1.5.0 gs-madrona==0.0.10 numpy imageio onnx onnxruntime
