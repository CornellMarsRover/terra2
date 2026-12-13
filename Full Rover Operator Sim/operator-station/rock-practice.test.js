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
    assert.deepEqual(rock.position,start);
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
