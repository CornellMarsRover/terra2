import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import * as T from 'three';
import {OBJLoader} from 'three/addons/loaders/OBJLoader.js';
import {linkage,makeSuspension,shockLength} from './suspension-visual.js';
import {moduleNames,roverGeometry} from './controls.js';
import rig from '../gazebo/suspension_fourbar_reference.json' with {type:'json'};

test('shock geometry shares the force curve and articulated CAD anchors',()=>{
  let previous=Infinity;
  for(let i=0;i<=120;i++){
    const q=rig.q_min_m+(rig.q_max_m-rig.q_min_m)*i/120;
    const p=linkage(q),[x,z]=rig.joints.topEye;
    assert(p.length<=previous);
    assert(Math.abs(Math.hypot(p.bottom[0]-x,p.bottom[1]-z)-p.length)<1e-10);
    previous=p.length;
  }
  for(const [q,length] of rig.profile)assert(Math.abs(shockLength(q)-length)<1e-10);
  assert(Math.abs(linkage(0).lower)<1e-5);
});

test('actual rover CAD: four coils shorten independently while their upper eyes stay put',()=>{
  const root=new T.Group(), wheels=moduleNames.map(()=>({}));
  const parts=makeSuspension(root,wheels,moduleNames,roverGeometry.corners);
  const cad=readFileSync(new URL('../drives/rover_base_description/meshes/suspension.obj',import.meta.url),'utf8');
  parts(new OBJLoader().parse(cad),new T.MeshStandardMaterial());
  const count=root.children.reduce((sum,o)=>sum+(o.geometry?.attributes.position.count??0),0);
  assert(count>0&&count<328960*3);
  const shocks=[0,4,8,12].map(i=>root.children[i]);
  const starts=shocks.map(g=>g.position.clone());
  const coils=shocks.map(g=>g.children.find(o=>o.morphTargetInfluences));
  const initial=coils.map(m=>m.morphTargetInfluences[0]);
  const lowerEye=g=>g.children.at(-2);
  const oldEyes=shocks.map(g=>lowerEye(g).getWorldPosition(new T.Vector3()));
  for(let i=0;i<4;i++){
    wheels[i].poseSuspension(.040);
    assert.equal(root.children[4*i+3].position.z,.040);
    assert(shocks[i].position.equals(starts[i]));
    assert(coils[i].morphTargetInfluences[0]<initial[i]-.27);
    assert(lowerEye(shocks[i]).getWorldPosition(new T.Vector3()).z > oldEyes[i].z+.020);
    const theta=linkage(.040).lower, lower=root.children[4*i+1];
    const u=new T.Vector3(moduleNames[i].startsWith('rear')?-1:1,moduleNames[i].endsWith('right')?-1:1,0).normalize();
    assert(u.applyQuaternion(lower.quaternion).z>Math.sin(theta)*.99);
    if (i<3) assert.equal(coils[i+1].morphTargetInfluences[0],initial[i+1]);
  }
});
