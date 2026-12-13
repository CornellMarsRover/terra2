import test from 'node:test';
import assert from 'node:assert/strict';
import {createRockPractice} from './rock-practice.js';

function fixture() {
  const scene = createRockPractice();
  const rock = scene.rocks[0];
  const start = [...rock.position];
  const step = (openingM,center=start,frame={}) => scene.step({
    center,axis:[0,1,0],approach:[1,0,0],openingM,dt:.025,...frame
  });
  return {scene,rock,start,step};
}

test('starts with three rocks resting on the arm practice floor',() => {
  const {scene} = fixture();
  assert.equal(scene.rocks.length,3);
  for (const rock of scene.rocks) assert.equal(rock.position[2] - rock.radius,-.45);
});

test('close misses when outside the two-pad envelope or already closed',() => {
  for (const offset of [[.06,0,0],[0,.012,0],[0,0,.025]]) {
    const {rock,start,step} = fixture();
    const missed = start.map((x,i)=>x+offset[i]);
    step(.085,missed); step(.02,missed); step(.02);
    assert.equal(rock.held,false);
    assert.ok(rock.position[2]>=start[2]);
  }
});

test('close around rock, follow the measured tool pose, release, fall and reset',() => {
  const {scene,rock,start,step} = fixture();
  const moved = [.66,-.28,-.18];
  step(.085); step(.034);
  assert.equal(rock.held,true);
  assert.deepEqual(rock.position,start);
  step(.034,moved);
  assert.deepEqual(rock.position,moved);
  step(.037,moved); // Do not release on a tiny aperture fluctuation.
  assert.equal(rock.held,true);
  step(.065,moved);
  assert.equal(rock.held,false);
  assert.ok(rock.position[2]<moved[2] && rock.position[2]>start[2]);
  for (let i=0;i<20;i++) step(.065,moved);
  assert.deepEqual(rock.position,[moved[0],moved[1],start[2]]);
  scene.reset();
  assert.deepEqual(rock.position,start);
  step(.02);
  assert.equal(rock.held,false);
});

test('a grasped rock retains offset in the rotating jaw frame',() => {
  const {rock,start,step} = fixture();
  const centered = [start[0]-.01,start[1],start[2]];
  step(.085,centered); step(.030,centered);
  assert.equal(rock.held,true);
  step(.03,[.7,-.2,0],{axis:[0,0,1],approach:[0,1,0]});
  assert.deepEqual(rock.position,[.7,-.19,0]);
});

test('single pad nudges a loose rock without lifting it into the jaws',()=>{
  const {rock,start,step}=fixture();
  const offCenter=[start[0],start[1]+.012,start[2]];
  step(.085,offCenter);
  step(.02,offCenter);
  assert.equal(rock.held,false);
  assert.ok(rock.position[1]<start[1]-.001);
  assert.equal(rock.position[2],start[2]);
});

test('orientated support gives independent visually matched jaw stops and follows rotation',()=>{
  const {scene,rock,start,step}=fixture();
  const frame={support:()=>[.015,.020]};
  const center=[start[0],start[1]-.002,start[2]];
  step(.085,center,frame);
  step(.022,center,frame);
  assert.equal(rock.held,true);
  assert.ok(Math.abs(scene.jawStops()[0]-.013)<1e-10);
  assert.ok(Math.abs(scene.jawStops()[1]-.022)<1e-10);
  assert.ok(Math.abs(scene.graspOpeningM()-.035)<1e-10);
  const orientation=[...rock.quaternion];
  step(.022,[.63,-.24,0],{...frame,axis:[0,0,1],approach:[0,1,0]});
  assert.notDeepEqual(rock.quaternion,orientation);
  step(.050,[.63,-.24,0],{...frame,axis:[0,0,1],approach:[0,1,0]});
  assert.equal(scene.jawStops(),null);
  assert.equal(rock.held,false);
});

test('an open tilted head can push a loose rock behind the pad envelope',()=>{
  const {rock,start,step}=fixture();
  const housing=[start[0]+.065,start[1],start[2]+.025];
  step(.08788,housing,{headRad:-.6});
  assert.equal(rock.held,false);
  assert.ok(rock.position[0]>start[0]+.004);
  assert.equal(rock.position[2],start[2]);
});

test('CAD housing broad phase leaves room in front of open jaws',()=>{
  const {rock,start,step}=fixture();
  step(.08788,[start[0]-.060,start[1],start[2]],{headRad:-.6});
  assert.deepEqual(rock.position,start);
});
