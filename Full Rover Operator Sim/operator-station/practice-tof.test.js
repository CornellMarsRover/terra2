import test from 'node:test';
import assert from 'node:assert/strict';
import {BoxGeometry,Mesh,PlaneGeometry,Quaternion,Vector3} from 'three';
import {createPracticeTof,tofBand} from './practice-tof.js';

test('green ends at 75% of tip range; yellow ends 75 mm beyond the tips',()=>{
  const tip=.055;
  assert.deepEqual([tip*.75-.000001,tip*.75,tip,tip+.075,tip+.075001,Infinity,NaN,-1].map(d=>tofBand(d,tip)),
    ['green','yellow','yellow','yellow','red','red','red','red']);
});

test('beam finds the nearest visible surface and follows head tilt',()=>{
  const origin=new Vector3(), upright=new Quaternion();
  const scan=createPracticeTof(.055);
  const rock=new Mesh(new BoxGeometry(.02,.02,.02));
  const floor=new Mesh(new PlaneGeometry(2,2));
  floor.position.z=.120;
  floor.rotateX(Math.PI);
  floor.updateMatrixWorld(true);
  for(const [xyz,expected] of [[[0,0,.048],'green'],[[0,0,.090],'yellow'],[[.04,0,.048],'red'],[[0,0,-.048],'red']]){
    rock.position.set(...xyz);
    rock.updateMatrixWorld(true);
    assert.equal(scan(origin,upright,[rock]),expected);
  }
  assert.equal(scan(origin,upright,[rock,floor]),'yellow');
  assert.equal(scan(origin,new Quaternion().setFromAxisAngle(new Vector3(1,0,0),Math.PI),[rock,floor]),'green');
});
