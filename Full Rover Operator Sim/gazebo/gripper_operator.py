"""Input validation for operator-only motion on the simulated ARM-0610."""

import math


def tool_target(event):
    """Return a bounded (kind, value), or None for a non-tool or invalid event."""
    if not isinstance(event, dict):
        return None
    kind, value = event.get("kind"), event.get("value")
    if kind not in ("head", "grip") or type(value) not in (float, int):
        return None
    try:
        if not math.isfinite(value):
            return None
    except OverflowError:
        return None
    low, high = (-math.pi / 2, 0.) if kind == "head" else (0., 1.)
    return kind, min(high, max(low, float(value)))
