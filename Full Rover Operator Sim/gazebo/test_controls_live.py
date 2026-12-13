#!/usr/bin/env python3
"""Assert that local HTTP commands change measured Gazebo state."""
import json
import os
from math import cos, degrees, hypot, remainder, sin, tau
from statistics import median
from time import monotonic, sleep
from urllib.error import URLError
from urllib.request import Request, urlopen

URL = "http://127.0.0.1:" + os.getenv("TERRA_GZ_PORT", "4174")
sequence = 0


def state():
    with urlopen(URL + "/api/sim/state", timeout=2) as response:
        return json.load(response)


def send(mode, motion=None, events=None):
    global sequence
    sequence += 1
    body = {"client": "terra-integration", "seq": sequence, "mode": mode,
            "motion": motion or {}, "events": events or []}
    req = Request(URL + "/api/sim/input", data=json.dumps(body).encode(),
                  headers={"Content-Type": "application/json", "Origin": URL})
    with urlopen(req, timeout=2) as response:
        assert response.status == 204


def until(check, timeout=15):
    deadline = monotonic() + timeout
    while monotonic() < deadline:
        try:
            measured = state()
            if check(measured):
                return measured
        except URLError:
            pass
        sleep(.12)
    raise RuntimeError("No verified feedback before timeout")


def hold(mode, motion, secs, events=None, samples=None):
    deadline = monotonic() + secs
    while monotonic() < deadline:
        send(mode, motion, events)
        events = None
        sleep(.065)
        if samples is not None:
            samples.append(state())
    return state()


def drive_direction_checks():
    start = hold("stop", {}, 1.)
    forward = hold("drive", {"x": .35}, 2.)
    reverse_samples = []
    reverse = hold("drive", {"x": -.35}, 2.1, samples=reverse_samples)

    def along_initial_heading(a, b):
        yaw = start["heading"] + tau / 2
        return (b["x"] - a["x"]) * cos(yaw) + (b["y"] - a["y"]) * sin(yaw)

    assert along_initial_heading(start, forward) > .15, (start, forward)
    backing = along_initial_heading(forward, reverse)
    assert backing < -.15, (forward, reverse)

    original = [wheel["angle"] for wheel in forward["wheels"]]
    assert len(original) == 4, original
    assert len(reverse_samples) >= 10, len(reverse_samples)
    for measured in [*reverse_samples, reverse]:
        assert len(measured["wheels"]) == 4, measured["wheels"]
    peaks = [max(degrees(abs(remainder(s["wheels"][i]["angle"] - angle, tau)))
                 for s in [*reverse_samples, reverse])
             for i, angle in enumerate(original)]
    assert max(peaks) < 4., peaks
    # A module already facing 180 degrees rolls backward for a forward
    # command. Check actual motion along the chassis axis, not raw signs.
    def wheel_forward_speed(wheel):
        return -wheel["speed"] * cos(wheel["angle"])

    fwd_speeds = [wheel_forward_speed(w) for w in forward["wheels"]]
    rev_speeds = [wheel_forward_speed(w) for w in reverse["wheels"]]
    assert all(v > .10 for v in fwd_speeds), fwd_speeds
    assert all(v < -.10 for v in rev_speeds), rev_speeds

    hold("stop", {}, .75)
    signed_yaw = []
    for direction in (1, -1):
        samples = []
        hold("drive", {"w": direction * .70}, 2.3, samples=samples)
        assert len(samples) >= 10, len(samples)
        yaw = median(s["twist"][2] for s in samples[len(samples)//2:])
        assert direction * yaw > .20, (direction, yaw)
        signed_yaw.append(yaw)
    stopped = hold("stop", {}, .75)
    assert max(map(abs, stopped["twist"])) < .10, stopped["twist"]
    print(f"PASS: Gazebo reversed {-backing:.2f} m; max steering change "
          f"{max(peaks):.1f} deg; signed yaw {signed_yaw[0]:+.2f}/"
          f"{signed_yaw[1]:+.2f} rad/s.")


def test():
    first = until(lambda s: s.get("backend") == "gazebo")
    hold("stop", {}, 1.)
    start = state()
    forward = hold("drive", {"x": .35}, 2.3)
    assert start["x"] - forward["x"] > .15, (first, start, forward)
    side = hold("drive", {"y": .30}, 3.)
    assert forward["y"] - side["y"] > .12, (forward, side)
    before = hold("stop", {}, 1.)
    q = before["q"][2]
    after = hold("arm", {}, 1., [{"kind": "fk", "joint": 2, "value": q + .28}])
    assert after["q"][2] - q > .17, (before, after)
    jogged = hold("arm", {}, .8, [{"kind": "nudge", "delta": [0, 0, .005]}])
    assert max(abs(a - b) for a, b in zip(after["q"], jogged["q"])) > .0005, (after, jogged)
    # No zero command is sent; wait out the real HTTP watchdog instead.
    hold("drive", {"x": .30}, .55)
    sleep(.9)
    stop = state()
    assert hypot(*stop["twist"][:2]) < .07, stop
    print(f"PASS: Gazebo drove {start['x'] - forward['x']:.2f} m forward, "
          f"{forward['y'] - side['y']:.2f} m sideways, exercised FK/IK, "
          "and stopped on stale input.")


if __name__ == "__main__":
    test()
    drive_direction_checks()
