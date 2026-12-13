import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {Quaternion,Vector3} from 'three';
import {clipAtFloor,lowestEndEffector,PRACTICE_FLOOR_Z,PRACTICE_READY} from './ee-floor.js';
import {createRockPractice} from './rock-practice.js';
import {fk,stepIK,jointBounds,jogWithAttitude,toolReactionTorques,floorPressure} from './arm.js';
import geo from '../0596 arm/arm_0596_description/meshes/arm_0610_contact/geometry.json' with {type:'json'};

const urdf=readFileSync(new URL('../0596 arm/arm_0596_description/urdf/arm_0596.urdf',import.meta.url),'utf8');
const vec=text=>new Vector3(...text.trim().split(/\s+/).map(Number));
const chain=[...urdf.matchAll(/<joint name="(joint_\d+)" type="continuous">([\s\S]*?)<\/joint>/g)]
  .map(([,name,xml])=>({name,offset:vec(xml.match(/<origin rpy="0 0 0" xyz="([^"]+)"/)[1]),
    frame:new Quaternion(),axis:vec(xml.match(/<axis xyz="([^"]+)"/)[1]).normalize()}));
const x=new Vector3(...geo.axes_flange.map(a=>a[0])).normalize();
const y=new Vector3(...geo.axes_flange.map(a=>a[1])).normalize();
const tool=new Vector3(...geo.origin_m).addScaledVector(x,.07104);
const bounds=jointBounds(chain);
const step=(p,z)=>clipAtFloor(chain,p,[...stepIK(chain,p.slice(0,6),new Vector3(0,0,z),0,0,bounds,tool).q,p[6],p[7]]);

test('the half-turned arm can still grasp each rock without entering the floor',()=>{
  const prior=[-.74026,1.288073,2.393125];
  PRACTICE_READY.forEach((ready,i)=>{
    assert(Math.abs(Math.abs(Math.atan2(Math.sin(ready[5]-prior[i]),Math.cos(ready[5]-prior[i])))-Math.PI)<1e-8);
    const task=createRockPractice();
    let p=[...ready,0,1];
    for(let j=0;j<18;j++){
      const move=step(p,-.005);
      assert(!move.blocked);
      p=move.motion;
      assert(lowestEndEffector(chain,p)>PRACTICE_FLOOR_Z);
    }
    const {point,orientation}=fk(chain,p.slice(0,6),tool);
    const feed=openingM=>task.step({center:point.toArray(),axis:y.clone().applyQuaternion(orientation).toArray(),
      approach:x.clone().applyQuaternion(orientation).toArray(),openingM,dt:.04});
    feed(.08788);feed(.040-Number(i===0)*.009);
    assert(task.rocks[i].held);
  });
});

test('downward jog stops at the CAD surface and immediately allows an upward move',()=>{
  let p=[...PRACTICE_READY[1],0,1];
  let stopped=false;
  for(let i=0;i<50;i++){
    const move=step(p,-.005);p=move.motion;
    assert(lowestEndEffector(chain,p)>=PRACTICE_FLOOR_Z);
    if(move.blocked){stopped=true;break;}
  }
  assert(stopped);
  assert(lowestEndEffector(chain,p)-PRACTICE_FLOOR_Z<.001);
  const up=step(p,.005);
  assert(!up.blocked);
  assert(lowestEndEffector(chain,up.motion)>lowestEndEffector(chain,p)+.002);
});

test('a slight vertical stick input accumulates real motion instead of falling below IK tolerance',()=>{
  const ready=[...PRACTICE_READY[1],0,1];
  for(const sign of [-1,1]){
    let p=ready;
    const start=fk(chain,p.slice(0,6),tool).point;
    for(let i=0;i<65;i++){
      const before=fk(chain,p.slice(0,6),tool).point;
      const move=step(p,sign*.00012);
      assert(!move.blocked);
      p=move.motion;
      const now=fk(chain,p.slice(0,6),tool).point;
      assert(sign*(now.z-before.z)>.00006,'nonzero jog was swallowed');
    }
    const end=fk(chain,p.slice(0,6),tool).point;
    assert(sign*(end.z-start.z)>.0065);
    assert(Math.hypot(end.x-start.x,end.y-start.y)<.00035);
  }
});


test('advanced Cartesian translation preserves wrist attitude in the CAD chain',()=>{
  let q=PRACTICE_READY[1].slice();
  const initial=fk(chain,q,tool),delta=new Vector3(0,0,.0015);
  for(let n=0;n<20;n++){
    const r=jogWithAttitude(chain,q,delta,initial.orientation,bounds,tool);
    assert(!r.limited);
    q=r.q;
  }
  const after=fk(chain,q,tool);
  assert(after.point.distanceTo(initial.point.clone().addScaledVector(delta,20))<.003);
  assert(after.orientation.angleTo(initial.orientation)<.002);
  const impossible=jogWithAttitude(chain,q,new Vector3(10,0,0),initial.orientation,bounds,tool);
  assert(impossible.limited);
  assert.deepEqual(impossible.q,q);
});

test('floor load only develops on contact and respects the force cap',()=>{
  assert.equal(floorPressure(0,.1,false,8,.1),0);
  const load=floorPressure(0,.1,true,8,.1);
  assert(load>6&&load<8);
  assert(floorPressure(load,-.1,true,8,.1)<load*.15);
  const q=PRACTICE_READY[1];
  const positive=toolReactionTorques(chain,q,tool,8);
  const negative=toolReactionTorques(chain,q,tool,-8);
  assert(positive.some(n=>Math.abs(n)>.1));
  assert(positive.every((n,i)=>Math.abs(n+negative[i])<1e-10));
});
