"""Rebuild the shared MDRS terrain from bundled survey data and authored practice rocks."""
import argparse
import json
import math
from pathlib import Path

import numpy as np
from scipy.interpolate import LinearNDInterpolator
from scipy.spatial import ConvexHull, Delaunay


DATA = Path(__file__).with_name("terrain") / "mdrs"
# Training fixtures, not mapped rocks or an official route. Coordinates are
# east/north of the surveyed origin; extents are metres at true scale.
ROCKS = (
    (-4.2, 1.35, .52, .38, .48, -12), (-5.6, 1.7, .31, .26, .28, 29),
    (-7.0, -.35, .63, .46, .62, 15), (-7.65, -.8, .24, .22, .23, -5),
    (-8.5, 2.3, .53, .34, .45, 54), (-8.9, -2.3, .39, .26, .32, 112),
    (-12.8, -1.65, .58, .38, .56, -36), (-13.9, -2.2, .30, .21, .30, 24),
    (-14.2, 2.55, .43, .31, .42, -47), (-17.5, -2.0, .71, .52, .69, 27),
    (-18.3, .1, .35, .25, .36, 82), (-20.7, 1.6, .49, .36, .46, 110),
    (-23.0, 3.7, .54, .48, .46, -28), (-23.5, 3.2, .30, .25, .18, -47),
    (-27.5, -1.5, .67, .47, .59, 14), (-32.0, -4.3, .61, .48, .52, -40),
    (-35.5, -1.4, .42, .33, .36, 72), (-42.4, -3.9, .59, .47, .64, 7),
)


def outward(vertices, faces):
    return [tuple(f[[0, 2, 1]] if np.dot(np.cross(vertices[f[1]]-vertices[f[0]],
            vertices[f[2]]-vertices[f[0]]), vertices[f[0]]-vertices.mean(axis=0)) < 0 else f)
            for f in faces]


def build():
    meta = json.loads((DATA / "sources.json").read_text(encoding="utf-8"))
    with np.load(DATA / "elevation.npz", allow_pickle=False) as raw:
        elevations = raw["metres"].astype(float)
    height, width = elevations.shape
    if (height, width) != (513, 513) or not np.isfinite(elevations).all():
        raise ValueError("Bundled elevation grid is invalid")
    e0, n0, e1, n1 = meta["extent"]
    dx, dy = (e1-e0)/width, (n1-n0)/height
    # Separate surveyed start for operator practice: a low-grade approach
    # east of a steeper western rise, not a competition start coordinate.
    row, col = 272, 208
    local_radius = 30  # almost 60 m in each direction, sampled at the source resolution
    radius = local_radius
    local = {(r, c) for r in range(row-radius, row+radius+1)
             for c in range(col-radius, col+radius+1)}
    far_r, far_c = [sorted({*range(0, extent, 6), extent-1}) for extent in (height,width)]
    used = sorted(local | {(r,c) for r in far_r for c in far_c})
    rows, cols = np.asarray(used).T
    base_height = elevations[row,col]
    xyz_m = np.column_stack(((cols-col)*dx, (row-rows)*dy, elevations[rows,cols]-base_height))
    xyz_cm = np.rint(xyz_m*100).astype(int)
    xyz_quant = xyz_cm / 100
    points = xyz_quant[:, :2]
    tri = Delaunay(points)
    triangles = []
    for a,b,c in tri.simplices:
        ab, ac = points[b]-points[a], points[c]-points[a]
        if ab[0]*ac[1]-ab[1]*ac[0] < 0:
            b,c=c,b
        triangles.append([int(a),int(b),int(c)])
    sampler = LinearNDInterpolator(tri, xyz_quant[:,2])
    terrain_edge = {tuple(sorted((a,b))) for f in triangles for a,b in
                    ((f[0],f[1]),(f[1],f[2]),(f[2],f[0]))}
    indexes = {rc: index for index,rc in enumerate(used)}
    # Tell the browser which triangle its fast local ray-to-ground sampler uses.
    diagonal = []
    for r in range(row-radius,row+radius):
        diagonal.append([int(tuple(sorted((indexes[r,c],indexes[r+1,c+1]))) in terrain_edge)
                         for c in range(col-radius,col+radius)])
    rock = []
    for i in range(8):
        angle = i * math.tau / 8
        for scale, z, azimuth in ((.77, 0., angle), (1.-.11*(i%3), .30+.15*(i%3), angle+.14),
                                   (.36+.06*(i%2), .78+.08*(i%4), angle+.29)):
            rock.append([round(scale*math.cos(azimuth),5), round(scale*math.sin(azimuth),5), z])
    rock = np.asarray(rock)
    rock_faces = outward(rock, ConvexHull(rock).simplices)
    placements = []
    for x,y,sx,sy,sz,yaw in ROCKS:
        pz = float(sampler(x,y))-.04
        placements.append({"xyz": [x,y,round(pz,5)], "scale": [sx,sy,sz], "yaw_deg": yaw})
    slice_r = slice(row-radius,row+radius+1)
    slice_c = slice(col-radius,col+radius+1)
    return {
        "name": "MDRS training area", "source": "USGS 3DEP + USDA NAIP; authored practice rocks",
        "survey_spacing_m": [dx,dy], "origin_navd88_m": base_height,
        "origin_easting_northing": [e0+(col+.5)*dx,n1-(row+.5)*dy],
        "texture_bounds_m": [-(col+.5)*dx, -(height-row-.5)*dy, (width-col-.5)*dx, (row+.5)*dy],
        "vertices_cm": xyz_cm.tolist(), "triangles": triangles,
        "local_heights_cm": np.rint((elevations[slice_r,slice_c]-base_height)*100).astype(int).tolist(),
        "local_axes_cm": [np.rint(np.arange(-radius,radius+1)*dx*100).astype(int).tolist(),
                          np.rint(np.arange(radius,-radius-1,-1)*dy*100).astype(int).tolist()],
        "local_diagonal": diagonal,
        "rock_vertices": rock.tolist(), "rock_triangles": np.asarray(rock_faces).tolist(),
        "rocks": placements,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DATA / "practice.json")
    args = parser.parse_args()
    args.output.write_text(json.dumps(build(), separators=(",", ":")) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
