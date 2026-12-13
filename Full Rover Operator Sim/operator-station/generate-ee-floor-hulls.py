"""Rebuild the arm-practice floor support vertices from the four rendered CAD meshes."""
import json
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull

STATION = Path(__file__).resolve().parent
MESHES = STATION.parent / "0596 arm/arm_0596_description/meshes/arm_0610_contact"
FACET = np.dtype([("normal", "<f4", 3), ("points", "<f4", (3, 3)), ("tag", "<u2")])

parts = {}
for name in ("base", "head", "left", "right"):
    path = MESHES / f"arm_0610_{name}.stl"
    points = np.unique(np.fromfile(path, dtype=FACET, offset=84)["points"].reshape(-1, 3), axis=0)
    hull = ConvexHull(points)
    parts[name] = np.round(points[hull.vertices].astype(float), 6).tolist()
    print(f"{name}: {len(points):,} CAD vertices to {len(parts[name])} exact hull supports")

(STATION / "end-effector-floor-hulls.json").write_text(
    json.dumps(parts, separators=(",", ":")) + "\n", encoding="utf-8", newline="\n"
)
