#!/usr/bin/env python3
"""Measure a forward-to-yaw transition from Gazebo's raw ROS joint feedback."""
import argparse
import csv
import math
import os
import threading
from time import monotonic

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

from compose_model import STEER_JOINTS
from test_controls_live import send, until


def trace():
    until(lambda s: s.get("backend") == "gazebo")
    rclpy.init()
    node = rclpy.create_node("terra_steering_measurement")
    samples = []
    phase = []
    errors = []
    done = threading.Event()

    def measure(message):
        angles = dict(zip(message.name, message.position))
        stamp = message.header.stamp.sec + message.header.stamp.nanosec*1e-9
        if all(j in angles for j in STEER_JOINTS):
            samples.append((stamp, phase[-1] if phase else "start",
                            *(angles[j] for j in STEER_JOINTS)))

    def command():
        try:
            for name, motion, duration in (
                ("forward", {"x": .34}, 1.05),
                ("yaw", {"w": .70}, 1.55),
                ("stop", {}, .45),
            ):
                phase.append(name)
                end = monotonic()+duration
                while monotonic()<end:
                    send("drive" if motion else "stop", motion)
                    done.wait(.035)
        except Exception as ex:
            errors.append(ex)
        finally:
            done.set()

    node.create_subscription(JointState, "/terra_gz/joints", measure, qos_profile_sensor_data)
    commands = threading.Thread(target=command, daemon=True)
    commands.start()
    try:
        while not done.is_set():
            rclpy.spin_once(node, timeout_sec=.05)
    finally:
        commands.join(timeout=2.)
        node.destroy_node()
        rclpy.shutdown()
    if errors:
        raise errors[0]
    if len(samples)<100:
        raise RuntimeError(f"Too few raw feedback samples: {len(samples)}")
    return samples


def report(samples, expect_limit):
    first = next(i for i, row in enumerate(samples) if row[1]=="yaw")
    window = samples[first-1:]
    a0 = window[0][2:]
    across = [math.degrees(max(abs(math.remainder(x-y, math.tau))
                               for x,y in zip(row[2:], a0))) for row in window]
    reach = next((t for t,d in zip(window, across) if d>=40.), None)
    if reach is None:
        raise RuntimeError(f"Yaw test never steered to 40 degrees: {max(across):.1f}")
    periods = []
    rates = []
    steps = []
    start = next(i for i, value in enumerate(across) if value>=2)
    for a,b in zip(window[start-1:],window[start:]):
        dt = b[0]-a[0]
        if not 0<dt<=.05:
            continue
        d = math.degrees(max(abs(math.remainder(u-v, math.tau))
                             for u,v in zip(b[2:],a[2:])))
        periods.append(dt); steps.append(d); rates.append(d/dt)
    def percentile(data, p):
        return sorted(data)[int((len(data)-1)*p)]
    print(f"{len(samples)} joint samples; median sample interval {1000*percentile(periods,.5):.1f} ms")
    print(f"Peak adjacent-sample turn {max(steps):.1f} deg; peak {max(rates):.0f} deg/s")
    print(f"2-to-40 deg rise time {reach[0]-window[start][0]:.3f} s")
    if expect_limit:
        assert max(rates)<140., max(rates)
        assert reach[0]-window[start][0]>.25


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--expect-limit", action="store_true")
    args=parser.parse_args()
    samples=trace()
    path=os.environ.get("TERRA_STEER_TRACE")
    if path:
        with open(path,"w",encoding="utf-8",newline="") as f:
            writer=csv.writer(f)
            writer.writerow(["sim_s","phase",*STEER_JOINTS])
            writer.writerows(samples)
    report(samples,args.expect_limit)
