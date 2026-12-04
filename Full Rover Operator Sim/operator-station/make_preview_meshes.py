"""Regenerate browser-only meshes with numpy, trimesh, and fast-simplification."""
from pathlib import Path
import trimesh
import numpy as np
import fast_simplification as fs
here=Path(__file__).resolve().parent
(here/"meshes-preview").mkdir(exist_ok=True)
for path in sorted((here.parent/'0596 arm'/'arm_0596_description'/'meshes').glob('*.stl')):
    m=trimesh.load_mesh(path,process=True)
    n=min(2800,len(m.faces))
    vertices, triangles=fs.simplify(np.ascontiguousarray(m.vertices,dtype=np.float64),np.ascontiguousarray(m.faces,dtype=np.int32),target_count=n)
    reduced=trimesh.Trimesh(vertices=vertices,faces=triangles,process=False)
    reduced.export(here/'meshes-preview'/path.name)
    print(path.name,len(m.faces),'->',len(triangles),flush=True)
