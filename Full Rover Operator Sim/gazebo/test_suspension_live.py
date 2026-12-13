"""Measure a short physical suspension drive through the loopback operator API."""
import json
from math import cos, hypot, isfinite, sin

from test_controls_live import hold, until


def has_travel(sample):
    feedback = sample.get("suspension")
    if sample.get("backend") != "gazebo" or not isinstance(feedback, dict):
        return False
    values = feedback.get("travel_m")
    return isinstance(values, list) and len(values) == 4 and all(isfinite(v) for v in values)


def main():
    until(has_travel, timeout=55)
    rest = hold("stop", {}, 2.0)
    samples = []
    try:
        end = hold("drive", {"x": .42}, 5.0, samples=samples)
    finally:
        stop = hold("stop", {}, 1.5)
    yaw = rest["heading"]
    arm_forward_m = -(end["x"]-rest["x"])*cos(yaw)-(end["y"]-rest["y"])*sin(yaw)
    measured = [x["suspension"]["travel_m"] for x in samples if has_travel(x)]
    assert len(measured) >= 8, "Suspension feedback did not reach the operator"
    travel = [[min(axis), max(axis)] for axis in zip(*measured, strict=True)]
    assert all(-.05 < lo <= hi < .14 for lo,hi in travel), travel
    assert max(hi-lo for lo,hi in travel) > .001, "No measured suspension response"
    assert arm_forward_m > .3, "Rover did not drive arm-first"
    assert hypot(*stop["twist"][:2]) < .12, "Rover failed its normal stop"
    print(json.dumps({"arm_forward_m": arm_forward_m, "suspension_samples": len(measured),
                      "rest_m": rest["suspension"]["travel_m"],
                      "minmax_m": travel, "end_speed_m_s": hypot(*stop["twist"][:2])}))


if __name__ == "__main__":
    main()
