#!/usr/bin/env python3
"""Assert that local HTTP commands change measured Gazebo state."""
import json
import os
from math import hypot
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


def hold(mode, motion, secs, events=None):
    deadline = monotonic() + secs
    while monotonic() < deadline:
        send(mode, motion, events)
        events = None
        sleep(.065)
    return state()


def test():
    first = until(lambda s: s.get("backend") == "gazebo")
    hold("stop", {}, 1.)
    start = state()
    forward = hold("drive", {"x": .35}, 2.3)
    assert forward["x"] - start["x"] > .15, (first, start, forward)
    side = hold("drive", {"y": .30}, 3.)
    assert side["y"] - forward["y"] > .12, (forward, side)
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
    print(f"PASS: Gazebo drove {forward['x'] - start['x']:.2f} m forward, "
          f"{side['y'] - forward['y']:.2f} m sideways, exercised FK/IK, "
          "and stopped on stale input.")


if __name__ == "__main__":
    test()
