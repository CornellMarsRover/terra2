"""Apply a validated, session-only setup to the isolated Gazebo force system."""
from dataclasses import replace
import re
import subprocess
from threading import Lock

FIELDS = ("spring_n_m", "preload_m", "compression_n_s_m", "rebound_n_s_m")
SERVICE = "/terra_gz/suspension/tune"


class SuspensionTuning:
    def __init__(self, profile, run=subprocess.run):
        self.startup = self.current = profile
        self.run = run
        self.lock = Lock()

    def state(self):
        return {name: {key: getattr(profile, key) for key in FIELDS}
                for name, profile in (("current", self.current), ("startup", self.startup))}

    def apply(self, setup):
        if not isinstance(setup, dict) or set(setup) != set(FIELDS):
            raise ValueError("Send all four suspension settings.")
        try:
            candidate = replace(self.startup, **setup)
        except OverflowError as error:
            raise ValueError('Suspension settings are out of range.') from error
        payload = " ".join(f"data: {getattr(candidate, key):.16g}" for key in FIELDS)
        with self.lock:
            try:
                reply = self.run(
                    ["gz", "service", "-s", SERVICE, "--reqtype", "gz.msgs.Double_V",
                     "--reptype", "gz.msgs.Boolean", "--timeout", "1200", "--req", payload],
                    capture_output=True, text=True, timeout=2.5, check=True,
                )
            except (OSError, subprocess.SubprocessError) as error:
                raise RuntimeError("No confirmation from the Gazebo suspension.") from error
            if not re.search(r"(?m)^\s*data:\s*true\s*$", reply.stdout):
                raise RuntimeError("No confirmation from the Gazebo suspension.")
            self.current = candidate
            return self.state()
