"""Drive a repeatable motion/parking route and measure the real Gazebo camera streams."""
import json
import math
import os
from threading import Event, Thread
from time import monotonic, sleep

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image
from test_controls_live import URL, hold, send, state, until

GOAL = (-1.55, -.85)
PHASES = [
    ("forward", {"x": .40}, 1.65, (1, 0, 0)),
    ("reverse", {"x": -.40}, 1.65, (-1, 0, 0)),
    ("left", {"y": .38}, 1.65, (0, 1, 0)),
    ("right", {"y": -.38}, 1.65, (0, -1, 0)),
    ("yaw", {"w": .64}, 1.65, (0, 0, 1)),
    ("arc", {"x": .36, "w": -.55}, 1.85, (1, 0, -1)),
]


def p95(values):
    return round(float(np.percentile(values, 95)), 1) if len(values) else None


def wrap(value):
    return math.remainder(value, math.tau)


def body_delta(before, after):
    x, y = after["x"]-before["x"], after["y"]-before["y"]
    a = before["heading"] + math.pi
    return (x*math.cos(a)+y*math.sin(a), -x*math.sin(a)+y*math.cos(a),
            wrap(after["heading"]-a))


class Feeds:
    def __init__(self, node, observer):
        self.clocks, self.front, self.observer = [], [], []
        self.info = set()
        node.create_subscription(Clock, "/clock", self.clock, qos_profile_sensor_data)
        node.create_subscription(Image, "/camera_0/image_raw", self.image, qos_profile_sensor_data)
        node.create_subscription(CameraInfo, "/camera_0/camera_info", self.camera_info, qos_profile_sensor_data)
        if observer:
            node.create_subscription(Image, "/terra_gz/observer/image",
                                     self.observe, qos_profile_sensor_data)

    @staticmethod
    def stamp(msg):
        return msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec

    def clock(self, msg):
        self.clocks.append((monotonic(), msg.clock.sec + msg.clock.nanosec*1e-9))

    def camera_info(self, msg):
        if msg.width == 320 and msg.height == 240 and msg.k[0] > 0:
            self.info.add((self.stamp(msg), msg.header.frame_id))

    def image(self, msg):
        t = monotonic()
        if (msg.width, msg.height, msg.encoding.lower()) != (320, 240, "rgb8"):
            return
        rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        small = rows[:, :msg.width*3].reshape(msg.height,msg.width,3)[::6,::6].copy()
        self.front.append((t, self.stamp(msg), msg.header.frame_id, small))

    def observe(self, msg):
        if (msg.width, msg.height) == (320, 240):
            self.observer.append(monotonic())


def image_delay(front, start, stop):
    refs = [f[3] for f in front if start-.30 <= f[0] < start]
    if len(refs) < 2:
        return None
    ref = np.median(refs, axis=0)
    jitter = max(float(np.mean(np.abs(x-ref))) for x in refs)
    level = max(.8, 3*jitter)
    frames = [(f[0], float(np.mean(np.abs(f[3]-ref)))) for f in front if start <= f[0] <= stop]
    for a, b in zip(frames, frames[1:]):
        if min(a[1], b[1]) >= level:
            return round((a[0]-start)*1000, 1)
    return None


def park():
    deadline = monotonic()+10
    while monotonic() < deadline:
        s = state()
        dx, dy = GOAL[0]-s["x"], GOAL[1]-s["y"]
        h = s["heading"]
        if math.hypot(dx,dy)<.12:
            break
        a = h + math.pi  # The command frame faces the arm; odom does not change.
        x, y = dx*math.cos(a)+dy*math.sin(a), -dx*math.sin(a)+dy*math.cos(a)
        scale = min(1.4, .50/max(math.hypot(x,y), .001))
        send("drive", {"x":x*scale, "y":y*scale, "w":max(-.35,min(.35,-h*.6))})
        sleep(.065)
    stopped = hold("stop", {}, 1.0)
    return dict(pose=[round(stopped[k],3) for k in ("x","y","heading")],
                xy_error_m=round(math.hypot(stopped["x"]-GOAL[0],stopped["y"]-GOAL[1]),3),
                speed_m_s=round(math.hypot(*stopped["twist"][:2]),4))


def run(data, observer):
    until(lambda s: s.get("backend")=="gazebo", timeout=60)
    deadline = monotonic()+55
    while len(data.front)<8 or not data.info or (observer and len(data.observer)<3):
        if monotonic()>deadline:
            raise RuntimeError(f"Warmup failed: front={len(data.front)} observer={len(data.observer)}")
        sleep(.1)
    phases = []
    began = monotonic()
    for name, cmd, duration, expected in PHASES:
        before = hold("stop", {}, .7)
        start = monotonic()
        after = hold("drive", cmd, duration)
        end = monotonic()
        x,y,w = body_delta(before,after)
        okay = all(not sign or value*sign > limit for value, sign, limit in
                   zip((x,y,w),expected,(.14,.14,.22),strict=True))
        row = dict(name=name, body_x_m=round(x,3), body_y_m=round(y,3),
                   heading_deg=round(math.degrees(w),1), passed=okay, start=start, end=end)
        phases.append(row)
        print(f"{name}: {x:+.2f} m x, {y:+.2f} m y, {math.degrees(w):+.1f} deg; pass={okay}", flush=True)
    park_start=monotonic()
    parked=park()
    ended = monotonic()
    clocks = [(t,c) for t,c in data.clocks if began <= t <= ended]
    frames = [f for f in data.front if began <= f[0] <= ended]
    moving = [(p["start"],p["end"]) for p in phases] + [(park_start,ended-1)]
    moving_frames = sum(any(a<=f[0]<=b for a,b in moving) for f in frames)
    frame_gaps = [1000*(b[0]-a[0]) for a,b in zip(frames,frames[1:])]
    for p in phases:
        p["image_motion_ms"] = image_delay(data.front,p.pop("start"),p.pop("end"))
    latency = [p["image_motion_ms"] for p in phases if p["image_motion_ms"] is not None]
    obs = [t for t in data.observer if began<=t<=ended]
    obs_fps = (len(obs)-1)/(obs[-1]-obs[0]) if len(obs)>1 else 0.
    result = dict(observer=observer, observer_fps=round(obs_fps,2), phases=phases, park=parked,
                  matched_camera_info=sum((f[1],f[2]) in data.info for f in frames),
                  frames=len(frames), front_route_fps=round(len(frames)/(ended-began),2),
                  front_drive_fps=round(moving_frames/sum(b-a for a,b in moving),2),
                  front_p95_gap_ms=p95(frame_gaps),
                  image_latency_trials=len(latency), image_latency_p95_ms=p95(latency),
                  real_time_factor=round((clocks[-1][1]-clocks[0][1])/(clocks[-1][0]-clocks[0][0]),3))
    print("ROUTE_RESULT="+json.dumps(result),flush=True)
    assert all(p["passed"] for p in phases), "A requested maneuver did not pass"
    assert parked["xy_error_m"] < .18 and parked["speed_m_s"] < .06, "Parking check failed"
    assert frames and result["matched_camera_info"] >= .95*len(frames)
    assert (obs_fps>0) == observer, "Observer feed missing or unexpectedly active"


def main():
    if os.getenv("ROS_DOMAIN_ID")!="180" or URL!="http://127.0.0.1:4184":
        raise RuntimeError("Expected isolated simulator")
    observer = os.getenv("TERRA_GZ_ROUTE_OBSERVER")=="1"
    rclpy.init()
    node = rclpy.create_node("terra_route_probe")
    data = Feeds(node,observer)
    done = Event()
    def spin():
        try:
            while not done.is_set():
                rclpy.spin_once(node,timeout_sec=.05)
        except ExternalShutdownException:
            pass
    worker=Thread(target=spin,daemon=True)
    worker.start()
    try:
        run(data,observer)
    finally:
        try:
            send("stop",{})
        except OSError:
            pass
        done.set()
        worker.join()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=="__main__":
    main()
