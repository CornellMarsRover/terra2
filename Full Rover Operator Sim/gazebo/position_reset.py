"""Return the simulated rover to its spawn pose without restarting the world."""
import math
import re
import subprocess
from time import monotonic, sleep


def reset_pose(spawn, read_state):
    def await_state(check, seconds):
        deadline = monotonic() + seconds
        while monotonic() < deadline:
            sample = read_state()
            if sample.get("backend") == "gazebo" and check(sample):
                return True
            sleep(.05)
        return False

    def stopped(s):
        return (math.hypot(*s["twist"][:2]) < .035 and abs(s["twist"][2]) < .10)

    if not await_state(stopped, 2.0):
        raise RuntimeError("Waiting for the rover to stop. Try Reset position again.")
    x, y, z, yaw = spawn
    pose = (f'name: "terra_rover" position: {{x: {x} y: {y} z: {z}}} '
            f'orientation: {{z: {math.sin(yaw/2)} w: {math.cos(yaw/2)}}}')
    try:
        reply = subprocess.run(
            ["gz", "service", "-s", "/world/empty/set_pose", "--reqtype", "gz.msgs.Pose",
             "--reptype", "gz.msgs.Boolean", "--timeout", "1500", "--req", pose],
            check=True, capture_output=True, text=True, timeout=2.2,
        )
    except (OSError, subprocess.SubprocessError) as error:
        raise RuntimeError("Gazebo did not confirm the position reset.") from error
    if not re.search(r"(?m)^\s*data:\s*true\s*$", reply.stdout):
        raise RuntimeError("Gazebo did not confirm the position reset.")
    def at_start(s):
        return (math.hypot(s["x"]-x, s["y"]-y) < .08 and
                abs(math.remainder(s["heading"]-yaw, math.tau)) < .14 and stopped(s))
    if not await_state(at_start, 2.2):
        raise RuntimeError("Gazebo accepted the reset, but the rover hasn’t settled at the start yet.")