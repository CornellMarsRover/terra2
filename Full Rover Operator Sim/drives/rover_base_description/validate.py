from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from generate import build
import json

p = Path(__file__).resolve().parent
cfg = json.loads((p/'rover_base.json').read_text())
urdf = ET.parse(p/'rover_base.urdf')
assert ET.tostring(urdf.getroot()) == ET.tostring(ET.fromstring(ET.tostring(build(cfg,p).getroot())))
links = {l.get('name'):l for l in urdf.findall('link')}
joints = urdf.findall('joint')
assert len(links)==10 and len(joints)==9
assert len({j.get('name') for j in joints})==9
edges = {j.find('child').get('link'): j.find('parent').get('link') for j in joints}
assert len(edges)==9 and links.keys() - edges.keys() == {'sim_chassis'}
assert len(urdf.findall('.//visual/geometry/mesh'))==15
assert len(urdf.findall('.//collision/geometry/cylinder'))==8
assert len(urdf.findall('.//collision/geometry/box'))==9
guards = [c for c in links["sim_chassis"].findall("collision") if c.get("name", "").startswith("guard_")]
assert len(guards) == 12 and len({g.get("name") for g in guards}) == 12
assert all(float(g.find("origin").get("xyz").split()[2]) >= .41 for g in guards)
for l in links:
    cur, seen = l, set()
    while cur in edges:
        assert cur not in seen
        seen.add(cur)
        cur = edges[cur]
    assert cur == 'sim_chassis'
for link, entries in cfg['meshes'].items():
    for entry in entries:
        file = p/entry['file']
        verts, faces = [], []
        with file.open() as obj:
            for line in obj:
                if line.startswith('v '): verts.append([float(x) for x in line.split()[1:]])
                if line.startswith('f '): faces.append([int(x) for x in line.split()[1:]])
        v, f = np.array(verts), np.array(faces)
        assert len(v)>8 and np.isfinite(v).all() and f.shape[1]==3
        assert f.min()>=1 and f.max()<=len(v)
        tri = v[f-1]
        assert np.all(np.linalg.norm(np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]),axis=1)>1e-13)
        if entry['file'].endswith('_tire.obj'):
            name=link.removesuffix('_wheel')
            tire=cfg['corners'][name]
            assert np.isclose(np.ptp(v[:,1]),tire['width'],atol=.0002)
            assert np.isclose(np.linalg.norm(v[:,[0,2]],axis=1).max(),tire['radius'],atol=.0002)
            assert np.isclose(v[:,2].min()+tire['steer_xyz'][2]+tire['hub_from_steer'][2],0,atol=.0002)
# Register the arm flange against independent landmarks measured on the top deck.
mount = urdf.find("joint[@name='arm_mount_joint']/origin")
mount_xyz = np.fromstring(mount.get('xyz'), sep=' ')
roll, pitch, yaw = np.fromstring(mount.get('rpy'), sep=' ')
assert roll == pitch == 0 and np.cos(yaw) < 0
c, s = np.cos(yaw), np.sin(yaw)
rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
def on_deck(point):
    return mount_xyz + rotation @ np.asarray(point)
assert np.allclose(on_deck([.045, 0, 0]), [-.19141553, -.05825006, .60380789], atol=.00005)
assert np.allclose(on_deck([.0825, -.0375, 0])[:2], [-.22905551, -.02089056], atol=.00005)
assert np.allclose(on_deck([.0825, .0375, 0])[:2], [-.22877502, -.09589003], atol=.00005)
for corner in cfg['corners']:
    sj=urdf.find(f"joint[@name='{corner}_steer_joint']")
    wj=urdf.find(f"joint[@name='{corner}_wheel_joint']")
    assert sj.find('axis').get('xyz')=='0 0 1' and wj.find('axis').get('xyz')=='0 1 0'
    assert wj.find('parent').get('link')==corner+'_steer'
# Independently verify seat measurements, wheel axes through the seat,
# unchanged tire contact, and visual interface clearance beyond the tread.
suspension = np.array([[float(x) for x in line.split()[1:4]]
    for line in (p/"meshes"/"suspension.obj").open() if line.startswith("v ")])
for name, wheel in cfg["corners"].items():
    seat = np.array(wheel["bearing_seat"])
    rim = suspension[(np.linalg.norm(suspension[:, :2]-seat[:2], axis=1)<.05) &
                     (np.abs(suspension[:, 2]-seat[2])<.00006)]
    assert len(rim) >= 100 and np.allclose((rim.min(0)+rim.max(0))/2, seat, atol=.00006)
    assert np.allclose(wheel["steer_xyz"], seat) and wheel["hub_from_steer"][:2] == [0.,0.]
    assert abs(seat[2] + wheel["hub_from_steer"][2] - wheel["radius"]) < .0003
    bridge, legs = wheel["sim_interface"][1], wheel["sim_interface"][2:]
    assert seat[2]+bridge["xyz"][2]-.5*bridge["size"][2] > 2*wheel["radius"]+.010
    assert all(abs(leg["xyz"][1])-.5*leg["size"][1] > .5*wheel["width"]+.007 for leg in legs)
    assert len(links[name+"_steer"].findall("visual")) == 5
if __name__=='__main__':
    print('Verified: URDF joint tree, 15 meshes, triangle indices/area, and aligned suspension seats, unobstructed tire clearance, and level contact.')
