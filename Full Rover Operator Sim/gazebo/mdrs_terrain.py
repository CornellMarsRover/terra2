"""Build a metric Gazebo terrain from the bundled public USGS surfaces."""
import json
import shutil
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import Delaunay

DATA = Path(__file__).with_name("terrain") / "mdrs"


def geometry(arena, output):
    meta = json.loads((DATA/"sources.json").read_text())
    with np.load(DATA/"elevation.npz", allow_pickle=False) as loaded:
        z = loaded["metres"]
    if z.shape != (513, 513) or not np.isfinite(z).all():
        raise ValueError("Invalid MDRS elevation grid")
    row, col = (meta["training_spawn"][k] for k in ("row","column"))
    e0,n0,e1,n1 = meta["extent"]
    dx,dy = (e1-e0)/z.shape[1], (n1-n0)/z.shape[0]
    # Keep 4 m samples around the driving start, and retain the surveyed
    # landforms at 8 m farther away. A single triangulation stitches the rings.
    fine_r = np.arange(max(0,row-32),min(513,row+33),2)
    fine_c = np.arange(max(0,col-32),min(513,col+33),2)
    samples = sorted({(r,c) for r in range(0,513,4) for c in range(0,513,4)} |
                     {(int(r),int(c)) for r in fine_r for c in fine_c})
    rows,cols = np.asarray(samples,dtype=int).T
    # Raster rows increase south; world +Y points north from the training spawn.
    x,y = (cols-col)*dx,(row-rows)*dy
    xy = np.column_stack((x,y))
    zz = z[rows,cols].astype(float)-float(z[row,col])
    gy,gx = np.gradient(z.astype(float),-dy,dx)
    gx,gy = gx[rows,cols],gy[rows,cols]
    normal = np.sqrt(gx*gx+gy*gy+1)
    faces = Delaunay(xy).simplices
    obj = output/"mdrs-ground.obj"
    shutil.copyfile(DATA/"ortho.jpg", output/"mdrs-ortho.jpg")
    (output/"mdrs-ground.mtl").write_text(
        "newmtl surveyed_ground\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nillum 1\nmap_Kd mdrs-ortho.jpg\n",
        encoding="ascii")
    with obj.open("w",encoding="ascii",newline="\n") as f:
        f.write("mtllib mdrs-ground.mtl\no mdrs_ground\nusemtl surveyed_ground\n")
        for i, (r,c) in enumerate(samples):
            f.write(f"v {x[i]:.6f} {y[i]:.6f} {zz[i]:.5f}\n")
        # Sample orthophoto pixel centers and flip raster rows to OBJ V coordinates.
        for r,c in samples:
            f.write(f"vt {(c+.5)/z.shape[1]:.8f} {1.-(r+.5)/z.shape[0]:.8f}\n")
        for i in range(len(samples)):
            f.write(f"vn {-gx[i]/normal[i]:.6f} {-gy[i]/normal[i]:.6f} {1/normal[i]:.6f}\n")
        for a,b,c in faces:
            ab,ac = xy[b]-xy[a],xy[c]-xy[a]
            if ab[0]*ac[1]-ab[1]*ac[0]<0:
                b,c=c,b
            f.write("f "+" ".join(f"{k+1}/{k+1}/{k+1}" for k in (a,b,c))+"\n")
    arena.remove(arena.find("./model[@name='floor']"))
    ground = ET.SubElement(arena,"model",name="mdrs_ground")
    ET.SubElement(ground,"static").text = "true"
    link = ET.SubElement(ground,"link",name="surveyed_surface")
    # Keep the tire-contact surface and the camera-visible surface coincident.
    for kind in ("collision","visual"):
        item = ET.SubElement(link,kind,name=f"ground_{kind}")
        mesh = ET.SubElement(ET.SubElement(item,"geometry"),"mesh")
        ET.SubElement(mesh,"uri").text = str(obj.resolve())
    arena.find("./scene/ambient").text = ".65 .66 .68 1"
    arena.find("./scene/background").text = ".57 .70 .81 1"
    arena.find("./scene/shadows").text = "false"
    arena.find("./light/cast_shadows").text = "false"
    info = {
        "near_grid_step_m":dx*2, "far_grid_step_m":dx*4, "absolute_spawn_z_m":float(z[row,col]),
        "spawn_heading_rad":meta["training_spawn"]["heading_rad"],
        "vertices":int(zz.size), "triangles":int(len(faces)),
        "origin_easting_northing":[e0+(col+.5)*dx,n1-(row+.5)*dy],
    }
    (output/"mdrs-runtime.json").write_text(json.dumps(info,indent=2)+"\n")
    return info
