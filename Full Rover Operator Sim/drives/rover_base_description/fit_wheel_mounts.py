"""Register the detached GLB wheel modules to the suspension bearing seats."""
from math import hypot
from pathlib import Path


def fit_wheel_mounts(cfg, meshes: Path):
    """Fit the four circular lower flange faces and seat the assembly there.

    The drive CAD has no connecting component across the export gap. The
    optional visual interface is a sim-only placeholder, not a manufactured part.
    """
    with (meshes / "suspension.obj").open() as f:
        verts = [tuple(map(float, line.split()[1:4])) for line in f if line.startswith("v ")]
    for side, spec in cfg["corners"].items():
        x, y, z = spec["steer_xyz"]
        hx, hy, hz = spec["hub_from_steer"]
        near = [(a, b, c) for a, b, c in verts if hypot(a-x, b-y) < .15]
        floor = min(c for _, _, c in near)
        face = [(a, b) for a, b, c in near if abs(c-floor) < .00006]
        xs, ys = zip(*face)
        cx, cy = (min(xs) + max(xs))/2, (min(ys) + max(ys))/2
        width_x, width_y = max(xs)-min(xs), max(ys)-min(ys)
        if len(face) < 30 or any(abs(w-.085) > .001 for w in (width_x, width_y)):
            raise ValueError(f"{side}: did not find the expected 85 mm bearing flange")
        if hypot(cx-x, cy-y) > .08 or not .030 < floor-z < .065:
            raise ValueError(f"{side}: registration drift outside expected DRV-0706 range")
        # At zero steer, preserve the existing gearbox-to-hub transform; the
        # wheel center moves to the suspension's bearing axis at the old height.
        spec["bearing_seat"] = [round(cx, 8), round(cy, 8), round(floor, 8)]
        spec["steer_xyz"] = spec["bearing_seat"].copy()
        spec["hub_from_steer"] = [0., 0., round(z + hz - floor, 8)]
        for entry in cfg["meshes"][side + "_steer"]:
            entry["xyz"] = [-hx, -hy, round(z-floor, 8)]
        # Clearance above the 293 mm tire crown and two legs outside the
        # 114 mm tread/wheel envelope. These are visuals, not contact surfaces.
        spec["sim_interface"] = [
            {"kind": "cylinder", "xyz": [0., 0., -.010], "radius": .035, "length": .022},
            {"kind": "box", "xyz": [0., 0., -.0225], "size": [.054, .182, .013]},
            *({"kind": "box", "xyz": [0., sign*.0765, -.040],
                "size": [.038, .020, .039]} for sign in (-1, 1)),
        ]
