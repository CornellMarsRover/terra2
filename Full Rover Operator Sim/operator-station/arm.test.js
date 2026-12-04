import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import {Vector3,Quaternion} from 'three';
import {fk,jointBounds,stepIK} from './arm.js';
const urdf=readFileSync(new URL('../0596 arm/arm_0596_description/urdf/arm_0596.urdf',import.meta.url),'utf8');
const chain=[...urdf.matchAll(/<joint name="(joint_\d+)" type="continuous">([\s\S]*?)<\/joint>/g)].map(([,name,raw])=>{
  const v=s=>new Vector3(...s.trim().split(/\s+/).map(Number));
  return {name,offset:v(raw.match(/<origin rpy="0 0 0" xyz="([^"]+)"/)[1]),frame:new Quaternion(),axis:v(raw.match(/<axis xyz="([^"]+)"/)[1]).normalize()};
});
const start=[0,-.35,.7,0,-.4,0];
test('each base-axis nudge moves the actual 0596 flange in the requested direction',()=>{
  assert.equal(chain.length,6);
  for(let i=0;i<3;i++)for(const sign of [-1,1]){
    const delta=new Vector3().setComponent(i,sign*.005);
    const result=stepIK(chain,start,delta);
    assert.equal(result.limited,false);
    const actual=fk(chain,result.q).point.sub(fk(chain,start).point);
    assert.ok(actual.distanceTo(delta)<.001);
  }
});
test('roll controls move J4 and J6 while unreachable translation fails without jumping',()=>{
  const gentle=stepIK(chain,start,new Vector3(),.03,-.02);
  assert.equal(gentle.q[3],-.02);assert.equal(gentle.q[5],.03);
  const unreachable=stepIK(chain,start,new Vector3(30,0,0));
  assert.equal(unreachable.limited,true);assert.deepEqual(unreachable.q,start);
});

test('shoulder zero is vertical and IK never exceeds its vertical-relative cap',()=>{
  const b=jointBounds(chain)[1];
  const up=new Vector3(0,0,1), axis=chain[1].axis;
  const projected=(v)=>v.addScaledVector(axis,-v.dot(axis)).normalize();
  const lower=chain[2].offset.clone().applyAxisAngle(axis,b.zero);
  assert.ok(projected(lower).distanceTo(projected(up.clone()))<1e-10);
  assert.ok(Math.abs((b.max-b.zero)-Math.PI/2)<1e-10);
  assert.ok(Math.abs((b.zero-b.min)-Math.PI/2)<1e-10);
  for(const limit of [b.min,b.max]){
    const q=start.slice();q[1]=limit>0?Math.PI:-Math.PI;
    for(const d of [new Vector3(),new Vector3(.03,.01,-.03)]){
      const actual=stepIK(chain,q,d).q[1];
      assert.ok(actual>=b.min&&actual<=b.max);
    }
  }
  console.log('Shoulder CAD angles (min, vertical, max):',...[b.min,b.zero,b.max].map(x=>(x*180/Math.PI).toFixed(2)));
});
