"""Generate the rover description from the specific DRV-0706 Inventor GLB."""
from pathlib import Path
import argparse
import hashlib
import json
import math
import re

import numpy as np
from generate import build
from fit_wheel_mounts import fit_wheel_mounts
from glb_mesh import GLB

HARDWARE = re.compile(r"^(MCMASTER|[0-9]{5}[A-Z][0-9]+[_:]|ISO |DIN |ANSI )", re.I)
DECK_COLOR = ".65 .68 .71 1"
LINK_COLOR = ".54 .13 .15 1"
GEAR_COLOR = ".25 .27 .29 1"
TIRE_COLOR = ".16 .155 .15 1"


def unit(v):
    return v / np.linalg.norm(v)


def rot_z(theta):
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c,-s,0],[s,c,0],[0,0,1]])


def bounds(v):
    return v.min(0), v.max(0)


def vec(v):
    return np.round(v, 8).tolist()


def export_obj(path, pieces, world_to_ros, ref, pivot=None, correction=None):
    # Weld matches on a fine grid to remove the duplicate normal/UV vertices
    # in the CAD tessellation. Drop the degenerate faces that result.
    all_v, all_f, offset = [], [], 0
    raw_faces = 0
    for v, f, _ in pieces:
        v = world_to_ros(v)
        if pivot is not None:
            v = (v-pivot) @ correction.T + pivot
        all_v.append(np.round((v-ref)*10000).astype(np.int32))
        all_f.append(f.astype(np.int64)+offset)
        offset += len(v)
        raw_faces += len(f)
    v, inv = np.unique(np.concatenate(all_v), axis=0, return_inverse=True)
    faces = inv[np.concatenate(all_f)]
    p = v[faces].astype(np.int64)
    nonzero = np.any(np.cross(p[:,1]-p[:,0], p[:,2]-p[:,0])!=0, axis=1)
    faces = faces[nonzero]
    _, unique = np.unique(np.sort(faces,axis=1),axis=0,return_index=True)
    faces = faces[np.sort(unique)]
    keep_v, index = np.unique(faces, return_inverse=True)
    v = v[keep_v]
    faces = index.reshape(-1,3)+1
    with path.open('w') as out:
        out.write('# DRV-0706 Inventor-derived display geometry, in metres\n')
        np.savetxt(out,v/10000,fmt='v %.4f %.4f %.4f')
        np.savetxt(out,faces,fmt='f %d %d %d')
    return {'vertices':len(v),'triangles':len(faces),'source_triangles':raw_faces}


def arm_mount_pose():
    # DRV-0687 upper deck: fit to the 13 vertices of the semicircular slot.
    # The 75 mm hole pair fixes the plate axes. Face the arm outboard at home.
    center = np.array([-.19141553, -.05825006, .60380789])
    yaw = math.pi + math.atan2(.00028049, .07499948)
    # joint_1 and the 90 mm square flange are centered 45 mm along base_link X.
    origin = center - rot_z(yaw) @ np.array([.045, 0, 0])
    return vec(origin), round(yaw, 10)


def convert(source, out):
    g = GLB(source)
    name = lambda i: g.nodes[i]['name']
    roots = {name(i): i for i in g.roots}
    base = roots['DRV-0687:1']
    stacks = [roots[f'actuator_stack:{i}'] for i in range(1,5)]
    tires = [roots[f'DRV-WHL1-000:{i}'] for i in range(1,5)]
    pivots = np.array([g.world[i][:3,3] for i in stacks])
    # +X follows the exported wheel grid toward Inventor +X. GLB is Y-up.
    fwd = unit((pivots[0]-pivots[1]+pivots[3]-pivots[2])/2)
    up = np.array([0,1,0])
    left = np.cross(up,fwd)
    rot = np.array([fwd,left,up])
    ground = min(g.points(i)[:,1].min() for i in tires)
    center = pivots.mean(0)
    center[1] = ground
    def world_to_ros(v):
        return (v-center) @ rot.T

    chassis_min, chassis_max = bounds(world_to_ros(g.points(base)))
    box_size = chassis_max-chassis_min
    mount, yaw = arm_mount_pose()
    cfg = dict(source='Inventor DRV-0706.glb, fitted preview geometry',
               arm_mount=mount, arm_mount_yaw=yaw,
               body_boxes=[dict(xyz=vec((chassis_min+chassis_max)/2), size=vec(box_size))],
               corners={},meshes={})
    out.mkdir(parents=True,exist_ok=True)
    (out/'meshes').mkdir(exist_ok=True)
    metrics = {}
    def add(key, filename, parts, color, ref=None, pivot=None, correction=None):
        filename = 'meshes/'+filename+'.obj'
        if ref is None:
            ref = np.zeros(3)
        stats = export_obj(out/filename,parts,world_to_ros,ref,pivot,correction)
        assert stats['triangles'] > 0
        metrics[filename] = stats
        cfg['meshes'].setdefault(key,[]).append(dict(file=filename,frame='link',rgba=color))

    excludes = {i for i,v in enumerate(g.nodes) if HARDWARE.match(v.get('name',''))}
    add('sim_chassis','chassis',g.get(base,excludes),DECK_COLOR)
    suspension = [i for i in g.roots if name(i).startswith('DRV-0686:')]
    assert len(suspension)==4
    add('sim_chassis','suspension', (p for i in suspension for p in g.get(i,excludes)), LINK_COLOR)
    fixed_excluded = {base,*stacks,*tires,*suspension}
    add('sim_chassis','mast_and_deck_equipment',
        (p for i in g.roots if i not in fixed_excluded for p in g.get(i,excludes)), GEAR_COLOR)

    for side, wh, st in zip(('front_right','rear_right','rear_left','front_left'),tires,stacks):
        pivot = world_to_ros(g.world[st][:3,3])
        axle = unit(rot @ g.world[wh][:3,1])
        assert abs(axle[2]) < 1e-6
        if axle[1]<0:
            axle = -axle
        correction = rot_z(math.pi/2-math.atan2(axle[1],axle[0]))
        points = (world_to_ros(g.points(wh))-pivot) @ correction.T + pivot
        lo, hi = bounds(points)
        hub = (hi+lo)/2
        radius = np.max(np.linalg.norm((points-hub)[:,[0,2]],axis=1))
        width = hi[1]-lo[1]
        assert .12 < radius < .18 and .06 < width < .18 and abs(lo[2]) < 1e-5
        children = {name(i):i for i in g.nodes[st]['children']}
        # The separate DRV-WHL1-000 tire and nested wheel_2 overlap; keep only
        # the external tire. Attach the wheel plate to the rolling link.
        redundant = children['wheel_2:1']
        drive_plate = children['wheel_plate:1']
        add(side+'_steer',side+'_steer',
            g.get(st,excludes | {redundant,drive_plate}),GEAR_COLOR,pivot,pivot,correction)
        add(side+'_wheel',side+'_tire',g.get(wh),TIRE_COLOR,hub,pivot,correction)
        add(side+'_wheel',side+'_plate',g.get(drive_plate),DECK_COLOR,hub,pivot,correction)
        cfg['corners'][side] = dict(steer_xyz=vec(pivot),hub_from_steer=vec(hub-pivot),
                                    radius=round(float(radius),8),width=round(float(width),8))

    fit_wheel_mounts(cfg, out/'meshes')
    (out/'rover_base.json').write_text(json.dumps(cfg,indent=2)+'\n')
    (out/'geometry_report.json').write_text(json.dumps(dict(
        source=source.name, source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        mesh_quantization_metres=.0001, meshes=metrics),indent=2)+'\n')
    build(cfg,out).write(out/'rover_base.urdf',encoding='utf-8',xml_declaration=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('source',type=Path)
    p.add_argument('output',type=Path)
    a=p.parse_args()
    convert(a.source,a.output)
