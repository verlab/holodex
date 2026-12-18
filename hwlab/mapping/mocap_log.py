"""Log every OptiTrack rigid-body sample to CSV (host time, frame, id, x, y, z, yaw, valid, err) until killed.

  python3 mocap_log.py --motive 150.164.212.163 out.csv
"""
import argparse
import os
import signal
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from natnet import NatNetClient  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("out")
ap.add_argument("--motive", default="150.164.212.163")
a = ap.parse_args()
f = open(a.out, "w", buffering=1)
f.write("t,frame,id,x,y,z,yaw,valid,err\n")
c = NatNetClient(a.motive, on_frame=lambda s: f.write(
    f"{s['t']:.6f},{s['frame']},{s['id']},{s['x']:.5f},{s['y']:.5f},{s['z']:.5f},{s['yaw']:.6f},{int(s['valid'])},{s['err']:.6f}\n"))
c.connect()
signal.signal(signal.SIGTERM, lambda *_: (c.close(), f.close(), os._exit(0)))
signal.signal(signal.SIGINT, lambda *_: (c.close(), f.close(), os._exit(0)))
while True:
    time.sleep(1)
