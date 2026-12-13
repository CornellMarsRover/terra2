"""Simulation-only 0596 arm and four-module swerve model. SI units."""
import json
import math
import sys
from pathlib import Path

import numpy as np

ARM_DIR = Path(__file__).resolve().parents[2] / "0596 arm"
sys.path.insert(0, str(ARM_DIR))
from arm_0596_ik import Arm  # Reuse the exported URDF chain and analytic Jacobian.

URDF = ARM_DIR / "arm_0596_description" / "urdf" / "arm_0596.urdf"
BASE_CONFIG = ARM_DIR.parent / "drives" / "rover_base_description" / "rover_base.json"
GEOMETRY = json.loads(BASE_CONFIG.read_text(encoding="utf-8"))
MODULE_NAMES = ("front_left", "front_right", "rear_left", "rear_right")
MODULES = tuple(GEOMETRY["corners"][name]["steer_xyz"][:2] for name in MODULE_NAMES)
RADII = tuple(GEOMETRY["corners"][name]["radius"] for name in MODULE_NAMES)
ARM_MOUNT = GEOMETRY["arm_mount"]
ARM_MOUNT_YAW = GEOMETRY["arm_mount_yaw"]
FIELDS = ("x", "y", "w", "dx", "dy", "dz", "roll", "forearm", "grip")
SCALES = (1.25, 1.25, 1.4, .14, .14, .14, .85, .85, .65)
EMPTY = dict.fromkeys(FIELDS, 0.0)
TIMEOUT = .25


def safe_number(value, limit):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return 0.0
    if not math.isfinite(value):
        return 0.0
    return min(limit, max(-limit, value))


def steer(command, old):
    result = []
    for (x, y), last in zip(MODULES, old, strict=True):
        vx = command["x"] - command["w"] * y
        vy = command["y"] + command["w"] * x
        speed = math.hypot(vx, vy)
        angle = math.atan2(vy, vx) if speed > 1e-6 else last["angle"]
        if abs(math.remainder(angle - last["angle"], math.tau)) > math.pi / 2:
            angle = math.remainder(angle + math.pi, math.tau)
            speed = -speed
        result.append({"angle": angle, "speed": speed})
    scale = 1.25 / max(1.25, *(abs(module["speed"]) for module in result))
    for module in result:
        module["speed"] *= scale
    return result, scale


class Sim:
    def __init__(self):
        self.arm = Arm(URDF)
        _, _, frame, axis = self.arm.chain[1]
        _, link, _, _ = self.arm.chain[2]
        up = frame.T @ np.array([0., 0., 1.])
        self.vertical = math.atan2(float(axis @ np.cross(link, up)),
            float(link @ up - (link @ axis) * (up @ axis)))
        self.lo = np.array([-math.pi] * 6)
        self.hi = np.array([math.pi] * 6)
        self.lo[1], self.hi[1] = self.vertical - math.pi / 2, self.vertical + math.pi / 2
        self.q = np.array([0., -.35, .7, 0., -.4, 0.])
        self.x = self.y = self.heading = 0.
        self.grip = .45
        self.modules = [{"angle": 0., "speed": 0., "roll": 0.} for _ in MODULES]
        self.limited = False
        self.twist = [0., 0., 0.]

    def jog(self, delta, wrist, forearm, grip):
        if np.any(delta) or wrist or forearm:
            target = self.arm.forward(self.q)[0] + delta
            trimmed = self.q.copy()
            trimmed[3] += forearm
            trimmed[5] += wrist
            trimmed = np.clip(trimmed, self.lo, self.hi)
            q = trimmed.copy()
            free = [0, 1, 2, 4]
            for _ in range(16):
                point, _, jac = self.arm.forward(q)
                residual = target - point
                if np.linalg.norm(residual) < .0004:
                    break
                j = jac[:3, free]
                step = j.T @ np.linalg.solve(j @ j.T + .003 * np.eye(3), residual)
                q[free] += np.clip(step, -.12, .12)
                q = np.clip(q, self.lo, self.hi)
            self.limited = np.linalg.norm(target - self.arm.forward(q)[0]) > .004
            self.q = trimmed if self.limited else q
        self.grip = min(1., max(0., self.grip + grip))

    def event(self, event):
        if not isinstance(event, dict):
            return
        if event.get("kind") == "fk":
            i, value = event.get("joint"), event.get("value")
            if type(i) is int and 0 <= i < len(self.q) and type(value) in (int, float) and math.isfinite(value):
                self.q[i] = np.clip(value, self.lo[i], self.hi[i])
                self.limited = False
        elif event.get("kind") == "nudge":
            value = event.get("delta")
            if isinstance(value, list) and len(value) == 3:
                self.jog(np.array([safe_number(x, .005) for x in value]),
                    safe_number(event.get("roll"), .018), safe_number(event.get("forearm"), .018),
                    safe_number(event.get("grip"), .05))

    def tick(self, raw, mode, dt):
        dt = max(0., min(dt, .05))
        cmd = {key: safe_number(raw.get(key), scale) for key, scale in zip(FIELDS, SCALES, strict=True)}
        # The unmodified CAD mount faces chassis -X. Operator inputs are
        # arm-first, while wheel kinematics and published odometry stay physical.
        output = {**cmd, "x": -cmd["x"], "y": -cmd["y"]} if mode == "drive" else EMPTY
        previous = self.modules
        self.modules, scale = steer(output, previous)
        for old, wheel, radius in zip(previous, self.modules, RADII, strict=True):
            wheel["roll"] = math.remainder(old["roll"] + wheel["speed"] * dt / radius, math.tau)
        self.twist = [output[key] * scale for key in ("x", "y", "w")]
        vx, vy, w = self.twist
        c, s = math.cos(self.heading), math.sin(self.heading)
        self.x += (c * vx - s * vy) * dt
        self.y += (s * vx + c * vy) * dt
        self.heading = math.remainder(self.heading + w * dt, math.tau)
        if mode == "arm":
            self.jog(np.array([cmd[k] * dt for k in ("dx", "dy", "dz")]),
                cmd["roll"] * dt, cmd["forearm"] * dt, cmd["grip"] * dt)

    def snapshot(self):
        return {"x": self.x, "y": self.y, "heading": self.heading, "q": self.q.tolist(),
            "grip": self.grip, "wheels": self.modules, "limited": bool(self.limited), "twist": self.twist}
