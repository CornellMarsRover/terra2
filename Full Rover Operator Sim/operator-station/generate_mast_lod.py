"""Rebuild the browser-only mast mesh using NumPy, SciPy and fast-simplification."""
from pathlib import Path

import fast_simplification
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

station = Path(__file__).resolve().parent
source = station.parent / "drives/rover_base_description/meshes/mast_and_deck_equipment.obj"
vertices, faces = [], []
for line in source.read_text(encoding="utf-8").splitlines():
    if line.startswith("v "):
        vertices.append([float(value) for value in line.split()[1:]])
    elif line.startswith("f "):
        faces.append([int(value)-1 for value in line.split()[1:]])
v, f = np.array(vertices), np.array(faces)
edges = f[:, [0,1,1,2,2,0]].reshape(-1,2)
n, ids = connected_components(coo_matrix((np.ones(len(edges)), edges.T),
                                           shape=(len(v),len(v))), directed=False)
vertices, faces, offset = [], [], 0
for component in range(n):
    original = f[ids[f[:,0]] == component]
    index, inverse = np.unique(original,return_inverse=True)
    points = v[index]
    # Simplify components independently to retain thin aerials and small camera housings.
    target = max(28,round(len(original)*.10))
    if len(original)>target:
        pv,pf = fast_simplification.simplify(points,inverse.reshape(-1,3),target_count=target)
        # Keep the same occupied envelope even where decimation drops an extremal vertex.
        spread = np.ptp(pv,axis=0)
        if len(pf) and np.all(spread>1e-7):
            points = (pv-pv.min(0))*np.ptp(points,axis=0)/spread+points.min(0)
        else:
            pf = inverse.reshape(-1,3)
    else:
        pf = inverse.reshape(-1,3)
    vertices.extend(points)
    faces.extend(pf+offset+1)
    offset += len(points)
with (station / "mast-lite.obj").open("w",encoding="utf-8",newline="\n") as out:
    out.write("# Browser LOD of DRV-0706 mast_and_deck_equipment.obj, metres.\n")
    np.savetxt(out,vertices,fmt="v %.5f %.5f %.5f")
    np.savetxt(out,faces,fmt="f %d %d %d")
print(f"{len(f):,} CAD triangles -> {len(faces):,} preview triangles in {n} parts")