#!/usr/bin/env python3
"""Measure Gazebo physics throughput and pacing using native world statistics."""
import json
import re
import statistics
import subprocess
import time
import urllib.request
import os


def duration(block, name):
    value = re.search(rf"{name} \{{([^}}]+)\}}", block)
    if not value:
        return None
    sec = re.search(r"\bsec:\s*(\d+)", value[1])
    ns = re.search(r"\bnsec:\s*(\d+)", value[1])
    return (int(sec[1]) if sec else 0) + (int(ns[1]) if ns else 0) * 1e-9


def main():
    url = f"http://127.0.0.1:{os.getenv('TERRA_GZ_PORT', '4174')}/api/sim/state"
    cutoff = time.monotonic() + 35
    while time.monotonic() < cutoff:
        try:
            with urllib.request.urlopen(url, timeout=1) as response:
                if json.load(response).get("backend") == "gazebo":
                    break
        except (OSError, ValueError):
            pass
        time.sleep(.25)
    else:
        raise SystemExit("Gazebo operator feedback did not become ready")
    cmd = ["gz", "topic", "-e", "-t", "/world/empty/stats"]
    with subprocess.Popen(cmd, stdout=subprocess.PIPE, text=True) as stream:
        try:
            output, _ = stream.communicate(timeout=12)
        except subprocess.TimeoutExpired:
            stream.terminate()
            output, _ = stream.communicate(timeout=5)
    factors = [float(x) for x in re.findall(r"real_time_factor:\s*([0-9.eE+-]+)", output)]
    sim = [duration(m[0], "sim_time") for m in re.finditer(r"sim_time \{[^}]+\}", output)]
    real = [duration(m[0], "real_time") for m in re.finditer(r"(?<!_)\breal_time \{[^}]+\}", output)]
    if len(factors) < 20 or len(sim) < 2 or len(real) < 2 or real[-1] <= real[0]:
        raise SystemExit(f"Insufficient timing data: {len(factors)} factors, {len(sim)} sim, {len(real)} wall")
    print(json.dumps({
        "sample_count": len(factors),
        "wall_seconds": round(real[-1] - real[0], 2),
        "real_time_percent": round(100 * (sim[-1] - sim[0]) / (real[-1] - real[0]), 1),
        "median_short_window_percent": round(100 * statistics.median(factors), 1),
        "p05_short_window_percent": round(100 * sorted(factors)[len(factors)//20], 1),
        "samples_below_80_percent": sum(f < .8 for f in factors),
    }), flush=True)


if __name__ == "__main__":
    main()
