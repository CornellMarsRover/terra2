"""Measure operator HTTP input to actual image motion at the local ROS subscriber."""
import json
import os
import sys
from threading import Event, Thread
from time import monotonic, sleep
from urllib.request import urlopen

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image

from test_controls_live import URL, hold, send, state, until


def timestamp(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def pct(values):
    return dict(zip(("p50", "p95", "max"), np.round(np.percentile(values, [50, 95, 100]), 2)))


class Samples:
    def __init__(self, node, mode):
        self.size = None if mode == "off" else tuple(map(int, mode.split("x")))
        self.frames, self.clocks, self.info = [], [], set()
        self.calibration = None
        node.create_subscription(Clock, "/clock", self.clock, qos_profile_sensor_data)
        if self.size:
            node.create_subscription(Image, "/camera_0/image_raw", self.image, qos_profile_sensor_data)
            node.create_subscription(CameraInfo, "/camera_0/camera_info", self.camera_info, qos_profile_sensor_data)

    def clock(self, msg):
        self.clocks.append((monotonic(), timestamp(msg.clock)))

    def camera_info(self, msg):
        if (msg.width, msg.height) != self.size or not (msg.k[0] > 0 and msg.k[4] > 0):
            raise ValueError("Unexpected camera calibration")
        self.calibration = [msg.width, msg.height, msg.k[0], msg.k[4], msg.k[2], msg.k[5]]
        self.info.add((timestamp(msg.header.stamp), msg.header.frame_id))

    def image(self, msg):
        arrival = monotonic()
        if msg.encoding.lower() != "rgb8" or (msg.width, msg.height) != self.size:
            raise ValueError(f"Unexpected image: {msg.encoding} {msg.width}x{msg.height}")
        pixels = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        rgb = pixels[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        # A thin horizontal band through the landmark reduces subscriber CPU cost.
        band = rgb[msg.height//3:2*msg.height//3:8]
        red, green, blue = [band[:, :, i] for i in range(3)]
        ys, xs = np.nonzero((green > 135) & (red < 90) & (blue < 90))
        center = float(xs.mean()) if len(xs) >= 8 else None
        self.frames.append((arrival, timestamp(msg.header.stamp), msg.header.frame_id, center))


def motion_latency(data):
    """Wait for stationary reference frames so slow renderers remain measurable."""
    results = []
    for trial in range(20):
        stopped = monotonic()
        reference = None
        while monotonic() - stopped < 12:
            send("stop", {})
            sleep(.06)
            quiet = [f[3] for f in data.frames if f[0] > stopped + .6 and f[3] is not None][-3:]
            if len(quiet) == 3 and np.ptp(quiet) <= data.size[0]/640:
                reference = float(np.median(quiet))
                break
        if reference is None:
            results.append({"status": "no stationary reference"})
            continue
        direction = -1 if reference > data.size[0]/2 else 1
        threshold = max(data.size[0]/640, float(np.ptp(quiet))+.1)
        start_index = len(data.frames)
        t0 = monotonic()
        latency = None
        while monotonic()-t0 < 8:
            send("drive", {"y": direction*.4})
            sleep(.055)
            frames = data.frames[start_index:]
            for a, b in zip(frames, frames[1:]):
                if all(f[0]>=t0 and f[3] is not None and (f[3]-reference)*direction >= threshold for f in (a,b)):
                    latency = round((a[0]-t0)*1000, 2)
                    break
            if latency is not None:
                break
        send("stop", {})
        results.append(dict(status="detected" if latency is not None else "timeout",
                            latency_ms=latency, reference_px=reference, threshold_px=threshold))
        if trial in (0, 9, 19):
            print(f"Image latency trial {trial+1}: {results[-1]}", flush=True)
    return results


def measure(data):
    until(lambda s: s.get("backend") == "gazebo", timeout=60)
    with urlopen(URL + "/?ros=1&lite=1", timeout=2) as response:
        assert response.status == 200 and b"Terra" in response.read()
    deadline = monotonic() + 90
    while not data.clocks or (data.size and (len(data.frames) < 8 or not data.info)):
        if monotonic() > deadline:
            raise RuntimeError(f"Warmup timed out: clocks={len(data.clocks)}, frames={len(data.frames)}, infos={len(data.info)}")
        sleep(.1)
    if data.size and all(f[3] is None for f in data.frames[-8:]):
        raise RuntimeError("Reference landmark is missing in camera pixels")

    hold("drive", {"y": .4}, 1.2)  # align the four modules before measuring steady reversals
    hold("stop", {}, 1.5)
    trials = []
    start = monotonic()
    quick = os.getenv("TERRA_GZ_CAMERA_QUICK") == "1"
    for i in range(8 if quick else 20):
        sign = (-1, 1)[i % 2]
        pre = state()
        quiet = [f[3] for f in data.frames if f[0] > monotonic()-.65 and f[3] is not None]
        t0 = monotonic()
        hold("drive", {"y": sign*.4}, .85)
        end = monotonic()
        post = state()
        hold("stop", {}, 1.1)
        samples = [f for f in data.frames if t0 <= f[0] <= end and f[3] is not None]
        latency = None
        jitter = None
        if data.size and len(quiet) >= 2:
            base = float(np.median(quiet))
            jitter = float(np.ptp(quiet))
            threshold = max(data.size[0]/640, jitter + .1)
            offsets = [(f[3]-base)*sign for f in samples]
            for k in range(len(samples)-1):
                if min(offsets[k:k+2]) >= threshold:
                    latency = round(1000*(samples[k][0]-t0), 2)
                    break
        trials.append(dict(start=t0, end=end, latency_ms=latency, idle_jitter_px=jitter,
                           lateral_metres=(post["y"]-pre["y"])*sign))
        if i in (0, 9, 19):
            print(f"Trial {i+1}: {trials[-1]}", flush=True)
    finish = monotonic()
    clocks = [(t,v) for t,v in data.clocks if start <= t <= finish]
    sec = clocks[-1][0]-clocks[0][0]
    sim = (clocks[-1][1]-clocks[0][1])*1e-9
    result = dict(wall_s=sec, sim_s=sim, real_time_factor=sim/sec, trials=trials,
                  drive_displacement_m=pct([t["lateral_metres"] for t in trials]))
    result["trials_with_signed_displacement"] = sum(t["lateral_metres"] > .005 for t in trials)
    if data.size:
        frames = [f for f in data.frames if start<=f[0]<=finish]
        gaps = np.diff([f[0] for f in frames])

        latencies = [t["latency_ms"] for t in trials if t["latency_ms"] is not None]
        result.update(frames=len(frames), fps=(len(frames)-1)/sum(gaps),
                      drive_fps=sum(t["start"] <= f[0] <= t["end"] for t in trials for f in frames)/sum(t["end"]-t["start"] for t in trials), gap_ms=pct(gaps*1000),
                      sim_frame_gap_ms=pct(np.diff([f[1] for f in frames])*1e-6),
                      matching_info=sum((f[1],f[2]) in data.info for f in frames),
                      optical_frames=sorted(set(f[2] for f in frames)), calibration=data.calibration,
                      detected_trials=len(latencies), latency_ms=pct(latencies) if latencies else None)
        print(f"Completed pacing window: {result['fps']:.2f} FPS, RTF {result['real_time_factor']:.3f}", flush=True)
        if not quick:
            pulse_results = motion_latency(data)
            pulse_values = [row["latency_ms"] for row in pulse_results if row["status"] == "detected"]
            result.update(motion_trials=pulse_results, motion_detections=len(pulse_values),
                          motion_latency_ms=pct(pulse_values) if pulse_values else None)
    print("CAMERA_BENCH_RESULT="+json.dumps(result),flush=True)


def main():
    if os.getenv("ROS_DOMAIN_ID")!="180" or URL!="http://127.0.0.1:4184":
        raise RuntimeError("Expected isolated benchmark instance")
    rclpy.init()
    node = rclpy.create_node("front_camera_benchmark")
    data = Samples(node, sys.argv[1])
    done = Event()
    def spin():
        while not done.is_set():
            rclpy.spin_once(node, timeout_sec=.05)
    worker = Thread(target=spin, daemon=True)
    worker.start()
    try:
        measure(data)
    finally:
        done.set()
        worker.join()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
