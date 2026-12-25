#!/usr/bin/env python3
"""HoloDex runtime: 50 Hz loop on the Orange Pi driving the ESP32-P4 with the Kalman controller or a student.

  # bench, no motion at all (never sends ENABLE/W/ACC): checks sensors, odometry and the controller's timing
  python -m hwlab.runtime.run --controller student --ckpt ~/holodex_models/runs/s17/last.pt --odom none --dry-run \\
      --plan "3:0,0,0"
  # on the floor (only with the operator at the switch): strafe left 0.25 m/s for 4 s, then stop 2 s
  python -m hwlab.runtime.run --controller kf --odom optitrack --mocap 150.164.212.163 --rb-id 1 --rb-yaw-deg -176.6 \\
      --plan "4:0,0.25,0;2:0,0,0"

  # on the floor with the real GICP in the loop (camera + GICP node up: hwlab/runtime/gicp_up.sh), OptiTrack as truth
  python -m hwlab.runtime.run --controller student --ckpt ~/holodex_models/runs/s17/last.pt --odom gicp \\
      --truth optitrack --rb-id 1 --rb-yaw-deg <measured> --plan "4:0.25,0,0;2:0,0,0"

Plan: "seconds:vx,vy,wz;..." [m/s, rad/s], body frame, run in order, then zero.
Logs (--out/<time>_<controller>/): meta.json, steps.jsonl (one line per control step), link.csv (every P4 message).
"""
import argparse
import hashlib
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import time

import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", ".."))
from hwlab.runtime import core, floor_slip, sources  # noqa: E402

MAX_V, MAX_WZ = 0.25, 0.8                       # conservative (2026-12-18): tile joints shake the robot when fast


def plan_reach(plan):
    """Largest distance from the start along the reference path [m]."""
    x = y = h = far = 0.0
    for dur, (vx, vy, wz) in plan:
        for _ in range(round(dur / core.CTRL_DT)):
            x += (math.cos(h) * vx - math.sin(h) * vy) * core.CTRL_DT
            y += (math.sin(h) * vx + math.cos(h) * vy) * core.CTRL_DT
            h += wz * core.CTRL_DT
            far = max(far, math.hypot(x, y))
    return far


class Abort(Exception):
    pass


def parse_plan(s):
    out = []
    for seg in s.split(";"):
        dur, v = seg.split(":")
        vx, vy, wz = (float(x) for x in v.split(","))
        if abs(vx) > MAX_V or abs(vy) > MAX_V or abs(wz) > MAX_WZ:
            raise ValueError(f"plan segment {seg}: limits {MAX_V} m/s, {MAX_WZ} rad/s")
        out.append((float(dur), (vx, vy, wz)))
    return out


def plan_cmd(plan, t):
    for dur, c in plan:
        if t < dur:
            return c
        t -= dur
    return None


BAG_TOPICS = ("/camera/depth/image_raw", "/camera/depth/camera_info", "/imu/data", "/odom/wheel", "/icp/odom", "/tf", "/tf_static")


class Bag:
    """ros2 bag of everything the GICP sees (every depth frame, ~1.1 GB/min), in <run>/bag: to redo the odometry offline
    with other parameters. On the cores the loop does not use. The OptiTrack is in natnet.bin, the rest in steps.jsonl."""

    def __init__(self, run, min_free_gb=5):
        if shutil.disk_usage(run).free < min_free_gb * 1e9:
            raise RuntimeError(f"less than {min_free_gb} GB free: no room to record")
        self.log_path, self.dir = os.path.join(run, "bag.log"), os.path.join(run, "bag")
        with open(self.log_path, "w") as f:
            self.p = subprocess.Popen(["taskset", "-c", "0-5", "ros2", "bag", "record", "-o", self.dir,
                                       # each message compressed before the card (slow); queue 0 = never drop a frame
                                       "--compression-mode", "message", "--compression-format", "zstd",
                                       "--compression-queue-size", "0", "--compression-threads", "2", *BAG_TOPICS],
                                      stdout=f, stderr=subprocess.STDOUT, start_new_session=True)

    def ready(self, timeout=15.0):
        """True once it is subscribed to the depth, the IMU and the odometry"""
        t_end = time.time() + timeout
        while time.time() < t_end and self.p.poll() is None:
            with open(self.log_path) as f:
                s = f.read()
            if all(f"Subscribed to topic '{t}'" in s for t in ("/camera/depth/image_raw", "/imu/data", "/icp/odom")):
                return True
            time.sleep(0.05)
        return False

    def close(self):
        if self.p.poll() is None:
            os.killpg(self.p.pid, signal.SIGINT)
            try:
                self.p.wait(20)
            except subprocess.TimeoutExpired:
                os.killpg(self.p.pid, signal.SIGTERM)
                print("[bag] did not close by itself: check it")
        meta = os.path.join(self.dir, "metadata.yaml")
        if not os.path.exists(meta):
            return print("[bag] NOT RECORDED, see", self.log_path)
        with open(meta) as f:
            L = [x.strip() for x in f]
        n, name = {}, None
        for x in L:                                  # only the per-topic block: name, then its message_count
            if x.startswith("name: "):
                name = x[6:]
            elif x.startswith("message_count: ") and name:
                n[name], name = int(x[15:]), None
        size = sum(os.path.getsize(os.path.join(self.dir, x)) for x in os.listdir(self.dir))
        print(f"[bag] {size / 1e9:.2f} GB, depth {n.get(BAG_TOPICS[0], 0)} frames, imu {n.get('/imu/data', 0)}, icp {n.get('/icp/odom', 0)}")


def md5(path):
    with open(path, "rb") as f:
        return hashlib.md5(f.read()).hexdigest()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--controller", choices=("ik", "kf", "student"), required=True,
                    help="ik = open loop (no correction), kf = Kalman baseline")
    ap.add_argument("--ckpt", default="", help="student checkpoint (finetune_student.py last.pt)")
    ap.add_argument("--torch-net", action="store_true", help="run the student network in torch (default: onnxruntime)")
    ap.add_argument("--cpu", type=int, default=7, help="pin the loop to this core (6, 7 = A76 on the Orange Pi 4 Pro); -1 = no")
    ap.add_argument("--aux-cpu", type=int, default=6, help="core of the helper threads (serial, ROS, NatNet); -1 = same as --cpu")
    ap.add_argument("--kf", default=os.path.expanduser("~/holodex_models/runs/classical/kf.pt"))
    ap.add_argument("--port", default="/dev/holodex-p4")
    ap.add_argument("--plan", default=None, help="required, except with --measure-floor")
    ap.add_argument("--measure-floor", default="", metavar="NAME", help="THE ROBOT MOVES 1.5 m left, back, 1.5 m forward: measures how "
                    "much this floor slips and writes <run>/floor_slip.json (floor_slip.py); --controller kf only")
    ap.add_argument("--measure-back", action="store_true", help="with --measure-floor: drive back to the start at the end (not measured)")
    ap.add_argument("--slip", default="", help="floor_slip.json: the Kalman starts from the slip measured there (any floor); --controller kf only")
    ap.add_argument("--dry-run", action="store_true", help="never send ENABLE/W/ACC; wheel speeds = the ramped target")
    ap.add_argument("--fw-acc", type=int, default=sources.FW_MAX_ACC,
                    help="firmware ramp [step Hz/s]: 30000 = 29.5 rad/s^2 (tested), 51000 = the sim's 50 rad/s^2 (untested)")
    ap.add_argument("--wheel-max", type=float, default=6.4,
                    help="[rad/s] no wheel is sent faster than this, corrections included (all four scaled together, as the "
                         "firmware does): 6.4 = 0.4 m/s. Above ~0.4 m/s the robot shakes on the lab's tile joints")
    ap.add_argument("--odom", choices=("none", "optitrack", "gicp"), default="optitrack")
    ap.add_argument("--truth", choices=("none", "optitrack"), default="none",
                    help="OptiTrack as ground truth only (log + bounds) when --odom is not optitrack")
    ap.add_argument("--mocap", default="150.164.212.163")
    ap.add_argument("--rb-id", type=int, default=1)
    ap.add_argument("--rb-yaw-deg", type=float, default=0.0, help="rigid body yaw offset (body x = mocap yaw - this)")
    ap.add_argument("--record", action="store_true", help="needs --odom gicp: record every depth frame and the IMU (ros2 bag)")
    ap.add_argument("--calib", default="", help="calib_mocap.py's json: sets --rb-yaw-deg and the pivot offset")
    ap.add_argument("--multicast", default="")
    ap.add_argument("--up", default="y")
    ap.add_argument("--natnet-version", default="")
    ap.add_argument("--mocap-hz", type=float, default=20.0, help="readings per second given to the controller")
    ap.add_argument("--mocap-delay-ms", type=float, default=80.0, help="extra delivery delay (camera-like)")
    ap.add_argument("--mocap-noise", choices=("none", "gicp_v2"), default="gicp_v2")
    ap.add_argument("--odom-bias", default="0,0", help="[m/s] vx,vy: false drift added to the OptiTrack given to the controller "
                    "(--odom optitrack only; the truth in the log stays clean)")
    ap.add_argument("--imu-batch", action="store_true", help="IMU held in packets of 112 ms, as fw 2.3.4 did")
    ap.add_argument("--imu-axes", default="x,y,z", help="robot axes from BNO086 axes, e.g. '-y,x,z'")
    ap.add_argument("--imu-scale", default="", help="imu_scale.py's json: corrects the scale of the gyro and of the IMU yaw")
    ap.add_argument("--no-imu", action="store_true", help="bench only (needs --dry-run): IMU at rest, level")
    ap.add_argument("--bounds", type=float, default=1.5, help="[m] abort beyond this distance from the start (mocap)")
    ap.add_argument("--odom-lost-s", type=float, default=None,
                    help="abort when the odometry is silent/invalid this long (default 3 s; 8 s with --odom gicp "
                         "--truth optitrack: the GICP can stay lost for seconds on a spin and OptiTrack guards the bounds)")
    ap.add_argument("--imu-lost-s", type=float, default=0.2)
    ap.add_argument("--p4-lost-s", type=float, default=0.3)
    ap.add_argument("--tilt-max", type=float, default=0.3, help="[rad] abort on tilt (gravity from the BNO)")
    ap.add_argument("--out", default=os.path.expanduser("~/holodex_runs"))
    ap.add_argument("--tag", default="")
    ap.add_argument("--yes", action="store_true", help="do not ask before ENABLE (testers: leave it off)")
    a = ap.parse_args()
    if a.no_imu and not a.dry_run:
        ap.error("--no-imu only with --dry-run")
    if a.record and a.odom != "gicp":
        ap.error("--record needs --odom gicp")
    bias = tuple(float(x) for x in a.odom_bias.split(","))
    if len(bias) != 2 or math.hypot(*bias) > 0.1:
        ap.error("--odom-bias: two values, at most 0.1 m/s")
    if any(bias) and a.odom != "optitrack":
        ap.error("--odom-bias needs --odom optitrack")
    if bool(a.plan) == bool(a.measure_floor):
        ap.error("--plan is required (and not used with --measure-floor)")
    if (a.measure_floor or a.slip) and a.controller != "kf":
        ap.error("--measure-floor and --slip only with --controller kf")
    if a.measure_back and not a.measure_floor:
        ap.error("--measure-back needs --measure-floor")
    slip = None
    if a.measure_floor:
        if a.slip or any(bias) or (a.odom == "none" and not a.dry_run):
            ap.error("--measure-floor: not with --slip, --odom-bias or --odom none")
        try:
            floor_slip.label(a.measure_floor)
        except ValueError as e:
            ap.error(str(e))
        a.plan = ";".join(f"{d:g}:" + ",".join(f"{v:g}" for v in c) for d, c in floor_slip.plan(a.measure_back))
    elif a.slip:
        try:
            slip = floor_slip.load(a.slip)
        except (OSError, ValueError) as e:
            ap.error(f"--slip: {e}")
    plan = parse_plan(a.plan)
    cal, rb_offset = None, (0.0, 0.0)
    if a.calib:
        if a.rb_yaw_deg:
            ap.error("--calib already sets --rb-yaw-deg")
        with open(os.path.expanduser(a.calib)) as f:
            cal = json.load(f)
        if cal["rb_id"] != a.rb_id:
            ap.error(f"{a.calib} is for rigid body {cal['rb_id']}")
        a.rb_yaw_deg, rb_offset = cal["rb_yaw_deg"], tuple(cal["rb_offset"])
    scale = None
    if a.imu_scale:
        with open(os.path.expanduser(a.imu_scale)) as f:
            scale = json.load(f)
    imu_scale = sources.ImuScale(scale)
    total = sum(d for d, _ in plan)
    reach = plan_reach(plan)
    if reach + 0.3 > a.bounds:
        ap.error(f"the plan goes {reach:.2f} m from the start and --bounds is {a.bounds} m: a normal tracking error "
                 f"would abort the run. If the floor is free, pass --bounds {reach + 0.4:.1f}")

    if not 0 < a.wheel_max <= 11.8:
        ap.error("--wheel-max: 0 to 11.8 rad/s")
    torch.set_num_threads(1)
    if a.cpu >= 0:          # helper threads (P4 serial, rclpy, NatNet) inherit this; the loop itself moves to --cpu below
        os.sched_setaffinity(0, {a.aux_cpu} if a.aux_cpu >= 0 else {a.cpu})
    sys.setswitchinterval(5e-4)                    # a helper thread may hold the GIL 0.5 ms, not the default 5 ms

    def make_ctl():
        if a.controller == "student":
            return core.StudentController(os.path.expanduser(a.ckpt), a.kf, onnx=not a.torch_net)
        return core.IKController() if a.controller == "ik" else core.KFController(
            a.kf, (slip["sx"], slip["sy"]) if slip else None, bool(a.measure_floor))

    if a.odom_lost_s is None:
        a.odom_lost_s = 8.0 if (a.odom == "gicp" and a.truth == "optitrack") else 3.0
    if a.controller == "student" and not a.ckpt:
        ap.error("--ckpt is required with --controller student")
    warm = core.Engine(make_ctl())                 # first calls are slow (allocations): not inside the real run
    warm.reset((0.0, 0.0, 0.0))
    rest = dict(gyro=[0.0] * 3, accel=[0.0, 0.0, 9.81], gravity=[0.0, 0.0, -9.81], wheel_vel=[0.0] * 4, yaw_est=0.0)
    for _ in range(20):
        warm.step(rest, (0.0, 0.0, 0.0))
    ctl = make_ctl()
    eng = core.Engine(ctl)

    run = os.path.join(a.out, time.strftime("%Y%m%d_%H%M%S") + f"_{a.controller}" + (f"_{a.tag}" if a.tag else "")
                       + ("_dry" if a.dry_run else ""))
    os.makedirs(run, exist_ok=False)
    meta = dict(args=vars(a), plan=plan, t0=time.time(), kf_md5=md5(a.kf),
                ckpt_md5=md5(os.path.expanduser(a.ckpt)) if a.ckpt else None, motor_map=sources.MOTOR_MAP,
                torch=torch.__version__, imu_scale=scale,
                floor_slip=dict(slip, file=os.path.abspath(os.path.expanduser(a.slip)), md5=md5(os.path.expanduser(a.slip))) if slip else None)
    pose_source = dict(gicp="GICP", none="none").get(a.odom, "OptiTrack standing in for the GICP "
                                                     f"({a.mocap_hz:g} Hz, {a.mocap_delay_ms:g} ms, noise {a.mocap_noise})")
    if slip:
        print(f"[slip] the Kalman starts from floor '{slip['floor']}', measured {slip['made']} with {slip['pose_source']}: "
              f"forward {slip['sx']:.3f}, strafe {slip['sy']:.3f}")
        if slip.get("kf_md5") != meta["kf_md5"]:
            print("[slip] measured with another Kalman file than the one of this run")
    if a.measure_floor:
        meta["measure_floor"] = dict(floor=a.measure_floor, pose_source=pose_source, spec=floor_slip.SPEC)
        print(f"[slip] measuring floor '{a.measure_floor}', pose from {pose_source}")
    meter = floor_slip.Meter(ctl.filt) if a.measure_floor else None
    p4 = sources.P4(a.port, os.path.join(run, "link.csv"), a.dry_run)
    imu_frame = sources.ImuFrame(a.imu_axes)
    odom = truth_src = bag = None
    stop = dict(flag=False)
    signal.signal(signal.SIGINT, lambda *_: stop.update(flag=True))
    log = open(os.path.join(run, "steps.jsonl"), "w")
    imu_log = open(os.path.join(run, "imu.csv"), "w")      # every BNO086 sample as it came (steps.jsonl keeps 50 Hz)
    imu_log.write("host_t,kind,esp_us,x,y,z,w\n")

    def log_imu(t, samples):
        if not imu_log.closed:
            imu_log.writelines(f"{t:.6f},{k},{us}," + ",".join(f"{x:.4f}" for x in v) + "\n" for k, us, v in samples)
    p4.imu_listeners.append(log_imu)
    enabled, rc = False, 0
    try:
        meta["cfg"] = p4.request("CFG")
        meta["status0"] = p4.request("STATUS")
        if meta["cfg"] is None:
            raise Abort("P4 does not answer CFG (is the client the only one on the port? LED red?)")
        print(f"[p4] {meta['cfg']}")
        p4.request("IMU ON")
        t_wait = time.time() + 2.0
        while not a.no_imu and not {"G", "Q"} <= p4.imu_latest().keys() and time.time() < t_wait:
            time.sleep(0.02)
        if not a.no_imu and not {"G", "Q"} <= p4.imu_latest().keys():
            raise Abort("no BNO086 stream (IMU ON gave nothing): check the IMU with 'holodex check'")
        if a.odom == "optitrack":
            ver = tuple(int(v) for v in a.natnet_version.split(".")) if a.natnet_version else None
            odom = sources.MocapOdom(a.mocap, a.rb_id, a.rb_yaw_deg, a.mocap_hz, a.mocap_delay_ms,
                                     sources.GICP_V2_NOISE if a.mocap_noise == "gicp_v2" else None,
                                     multicast=a.multicast, up=a.up, version=ver,
                                     raw_path=os.path.join(run, "natnet.bin"), rb_offset=rb_offset, bias=bias)
            meta["natnet"] = odom.info
        elif a.odom == "gicp":
            odom = sources.GicpOdom(imu_frame=imu_frame)
            p4.imu_listeners.append(odom.on_imu)           # the GICP node's /imu/data (its yaw guess)
            if a.record:
                bag = Bag(run)
                if not bag.ready():
                    raise Abort(f"the recorder did not start: see {bag.log_path}")
            t_w = time.time()
            while time.time() - t_w < 1.0:                 # wheel odometry flowing before the node is asked for a pose
                odom.feed_wheels(time.time(), [0.0] * 4)
                time.sleep(0.02)
        else:
            odom = sources.NoOdom()
        odom.start()
        meta["origin"] = getattr(odom, "origin", None)
        truth_src = None
        if a.truth == "optitrack" and a.odom != "optitrack":     # ground truth only: logging and the bounds check
            ver = tuple(int(v) for v in a.natnet_version.split(".")) if a.natnet_version else None
            truth_src = sources.MocapOdom(a.mocap, a.rb_id, a.rb_yaw_deg, multicast=a.multicast, up=a.up,
                                          version=ver, raw_path=os.path.join(run, "natnet.bin"),
                                          rb_offset=rb_offset)
            meta["natnet"] = truth_src.info
            truth_src.start()
            meta["truth_origin"] = truth_src.origin
            meta["rb_ref"] = truth_src.fit.ref
        elif a.odom == "optitrack":
            meta["rb_ref"] = odom.fit.ref
        if cal:
            meta["calib"] = cal
            if cal.get("rb_ref") != (meta.get("rb_ref") or {}).get("made"):
                raise Abort("the calibration is for another marker pattern: repeat calib_mocap.py")
            x, y, h = (truth_src or odom).origin
            mx, my, mh = cal["mark"]
            dx, dy = x - mx, y - my
            print(f"[mark] start is {100 * (math.cos(mh) * dx + math.sin(mh) * dy):+.1f} cm ahead, "
                  f"{100 * (-math.sin(mh) * dx + math.cos(mh) * dy):+.1f} cm left, "
                  f"{math.degrees(math.remainder(h - mh, 2 * math.pi)):+.1f} deg from the mark")
        rest = lambda: {"G": (time.time(), [0.0, 0.0, 0.0]), "A": (time.time(), [0.0, 0.0, 9.81]),  # noqa: E731
                        "Q": (time.time(), [0.0, 0.0, 0.0, 1.0])}
        imu_now = rest if a.no_imu else sources.HeldImu(p4.imu_latest) if a.imu_batch else p4.imu_latest
        imu_scale.yaw(sources.quat_yaw(imu_now()["Q"][1]))      # zero of the yaw
        with open(os.path.join(run, "meta.json"), "w") as f:
            json.dump(meta, f, indent=1, default=str)

        if not a.dry_run:
            if not a.yes and input(f"ENABLE motors and run {total:.1f} s of '{a.plan}' with {a.controller}? "
                                   "Operator at the switch? [y/N] ").strip().lower() != "y":
                raise Abort("operator said no")
            r = p4.request(f"ACC {a.fw_acc}")
            if r is None or not r.startswith("ACK"):
                raise Abort(f"ACC refused: {r}")
            if p4.request("ENABLE") is None:
                enabled = True                             # unknown state: the cleanup must still send STOP + DISABLE
                raise Abort("ENABLE not acknowledged")
            enabled = True
            t_en = time.time()                             # ENABLE holds the P4 ~0.45 s without IMU samples: wait for new ones
            while not a.no_imu and min(p4.imu_latest()[c][0] for c in "GQ") < t_en:
                if stop["flag"] or time.time() - t_en > 2.0:
                    raise Abort("Ctrl-C" if stop["flag"] else "no IMU samples after ENABLE")
                time.sleep(0.005)

        eng.reset(plan[0][1])
        if a.cpu >= 0:
            os.sched_setaffinity(0, {a.cpu})       # this thread only: every helper thread already exists, on --aux-cpu
        t_k = time.monotonic()
        host0 = time.time()
        k, overruns, n_lim = 0, 0, 0
        lost_since = None
        while True:
            if k:
                t_k += core.CTRL_DT
                if time.monotonic() - t_k > core.CTRL_DT:  # a whole period late: start again from now, no burst
                    t_k, overruns = time.monotonic(), overruns + 1
            while time.monotonic() < t_k:
                time.sleep(min(0.002, max(0.0, t_k - time.monotonic())))
            now = time.time()
            if stop["flag"]:
                raise Abort("Ctrl-C")
            cmd = plan_cmd(plan, k * core.CTRL_DT)
            if cmd is None:
                break
            # --- sensors
            st = p4.poll_status()
            imu = imu_now()
            if now - imu["G"][0] > a.imu_lost_s or now - imu["Q"][0] > a.imu_lost_s:
                raise Abort(f"IMU silent for {now - min(imu['G'][0], imu['Q'][0]):.2f} s")
            if not a.dry_run and k > 5 and now - p4.last_reply_t > a.p4_lost_s:
                raise Abort(f"P4 silent for {now - p4.last_reply_t:.2f} s")
            q = imu["Q"][1]
            grav = imu_frame(sources.gravity_body(q))
            if math.acos(max(-1.0, min(1.0, -grav[2] / 9.81))) > a.tilt_max:
                raise Abort("tilted beyond --tilt-max")
            if a.dry_run or st is None or "act_hz" not in st:
                wheel = eng.wheel_target[0].tolist()
            else:
                wheel = sources.fw_to_wheels([h / sources.HZ_PER_RAD_S for h in st["act_hz"]])
            sens = dict(gyro=imu_scale.gyro(imu_frame(imu["G"][1])), accel=imu_frame(imu["A"][1]) if "A" in imu else [0.0, 0.0, 9.81],
                        gravity=grav, wheel_vel=wheel, yaw_est=imu_scale.yaw(sources.quat_yaw(q)))
            # --- odometry
            readings = odom.poll(now)
            for r in readings[-1:]:
                eng.odom_reading(r, round((now - r["t"]) / core.CTRL_DT))
            if readings:
                lost_since = None if readings[-1]["valid"] else (lost_since or now)
            elif a.odom != "none" and odom.age(now) > a.odom_lost_s:
                raise Abort(f"odometry silent for {odom.age(now):.1f} s")
            if lost_since and now - lost_since > a.odom_lost_s:
                raise Abort("odometry invalid (rigid body lost?)")
            if hasattr(odom, "feed_wheels"):
                odom.feed_wheels(now, wheel)
            truth = truth_src.truth() if truth_src else (odom.truth() if hasattr(odom, "truth") else None)
            if truth and math.hypot(truth["x"], truth["y"]) > a.bounds:
                raise Abort(f"out of bounds: ({truth['x']:+.2f}, {truth['y']:+.2f}) m from the start")
            # --- control
            t0 = time.perf_counter()
            if meter:
                meter.before(k, now, readings)
            out = eng.step(sens, cmd)
            if meter:
                meter.after(k)
            t_ctl = time.perf_counter() - t0
            w_fw = sources.wheels_to_fw(out["wheel_target"][0].tolist())
            peak = max(abs(w) for w in w_fw)
            if peak > a.wheel_max:
                w_fw = [w * a.wheel_max / peak for w in w_fw]
                n_lim += 1
            if not a.dry_run:
                p4.send("W " + " ".join(f"{v:.4f}" for v in w_fw))
            row = dict(k=k, t=now - host0, cmd=list(cmd), obs=out["obs"][0].tolist(), msg=out["msg"][0].tolist(),
                       delay=out["delay"], n_read=len(readings), action=out["action"][0].tolist(),
                       raw_action=out["raw_action"][0].tolist(),
                       kf_action=None if out["kf_action"] is None else out["kf_action"][0].tolist(),
                       wheel_target=out["wheel_target"][0].tolist(), w_fw=w_fw, ctl_ms=round(1e3 * t_ctl, 3),
                       late_ms=round(1e3 * (time.monotonic() - t_k), 3), overruns=overruns,
                       status=st and st.get("act_hz"),
                       truth=truth)
            log.write(json.dumps(row) + "\n")
            if k % 50 == 0:
                print(f"[{k * core.CTRL_DT:5.1f}s] cmd {cmd} a {[round(v, 2) for v in row['action']]} "
                      f"msg valid {row['msg'][6]:.0f} ctl {row['ctl_ms']:.1f} ms")
            k += 1
        if n_lim:
            print(f"[limit] --wheel-max {a.wheel_max} rad/s held the wheels back in {n_lim} of {k} steps")
        if meter:
            res = meter.result()
            if a.dry_run:
                print("[slip] dry run: the robot did not move, nothing measured or written")
            else:
                path = floor_slip.save(run, res, floor=a.measure_floor, pose_source=pose_source, odom=a.odom, kf=os.path.basename(a.kf),
                                       kf_md5=meta["kf_md5"], imu_scale=scale, wheel_limited_steps=n_lim)
                if not res["ok"]:
                    raise Abort("floor calibration refused: " + "; ".join(res["problems"]) + f" ({path})")
                print(f"[slip] floor '{a.measure_floor}': forward {res['sx']:.3f} (sd {res['sd_x']:.3f}), strafe {res['sy']:.3f} "
                      f"(sd {res['sd_y']:.3f}; left {res['sy_left']:.3f}, right {res['sy_right']:.3f})\n[slip] {path}")
    except (Abort, RuntimeError) as e:          # RuntimeError: a source could not start (no frames, dry guard)
        print(f"[abort] {e}")
        rc = 2
    finally:
        if enabled:
            for c in ("STOP", "DISABLE"):
                if p4.request(c) is None:
                    print(f"[!!] {c} not acknowledged: CUT THE POWER")
        p4.request("IMU OFF")
        log.close()
        if odom:
            odom.close()
        if truth_src:
            truth_src.close()
        p4.close()
        imu_log.close()
        if bag:
            bag.close()
        t_sync = time.time()
        os.sync()               # the Orange Pi commits to the card only every 10 min: the main switch lost a run (2026-12-18)
        print(f"[sync] on the card after {time.time() - t_sync:.1f} s: the robot can be switched off")
        print(f"[log] {run}")
    return rc


if __name__ == "__main__":
    sys.exit(main())
