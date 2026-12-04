"""Read the Inventor export geometry without executing any external content."""
from functools import lru_cache
from pathlib import Path
import json
import struct
import numpy as np


class GLB:
    def __init__(self, path):
        data = Path(path).read_bytes()
        assert struct.unpack_from('<4sII', data) == (b'glTF', 2, len(data))
        jlen, jt = struct.unpack_from('<II', data, 12)
        assert jt == 0x4e4f534a
        self.doc = json.loads(data[20:20+jlen])
        pos = 20+jlen
        blen, bt = struct.unpack_from('<II', data, pos)
        assert bt == 0x004e4942 and blen == len(data)-pos-8
        self.buf = memoryview(data)[pos+8:]
        self.nodes = self.doc['nodes']
        self.roots = self.doc['scenes'][self.doc.get('scene',0)]['nodes']
        self.world = {}
        self.index(self.roots, np.eye(4))

    def index(self, children, parent):
        for i in children:
            node = self.nodes[i]
            if 'matrix' in node:
                local = np.array(node['matrix']).reshape((4,4), order='F')
            elif any(k in node for k in ('rotation','translation','scale')):
                raise ValueError(f"Unrecognized transform on node {i}")
            else:
                local = np.eye(4)
            self.world[i] = parent @ local
            self.index(node.get('children', ()), self.world[i])

    def acc(self, i):
        a = self.doc['accessors'][i]
        v = self.doc['bufferViews'][a['bufferView']]
        dtype = np.dtype({5121:'u1',5123:'<u2',5125:'<u4',5126:'<f4'}[a['componentType']])
        n = {'SCALAR':1,'VEC3':3}[a['type']]
        assert v['buffer']==0 and 'sparse' not in a
        return np.ndarray((a['count'],n),dtype=dtype,buffer=self.buf,
                          offset=v.get('byteOffset',0)+a.get('byteOffset',0),
                          strides=(v.get('byteStride',n*dtype.itemsize),dtype.itemsize))

    @lru_cache(None)
    def mesh(self, i):
        for p in self.doc['meshes'][i]['primitives']:
            if p.get('mode',4)!=4:
                raise ValueError('Expected triangle meshes')
        return [(self.acc(p['attributes']['POSITION']),self.acc(p['indices']).reshape(-1,3),
                 p.get('material')) for p in self.doc['meshes'][i]['primitives']]

    def get(self,i,exclude=None):
        if exclude and i in exclude:
            return
        node = self.nodes[i]
        if 'mesh' in node:
            tf = self.world[i]
            for v,f,mat in self.mesh(node['mesh']):
                face = f if np.linalg.det(tf[:3,:3])>0 else f[:,::-1]
                yield (v @ tf[:3,:3].T + tf[:3,3],face,mat)
        for k in node.get('children',()):
            yield from self.get(k,exclude)

    def points(self,i):
        return np.concatenate([v for v,f,m in self.get(i)])
