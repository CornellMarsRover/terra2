import {readFileSync} from 'node:fs';
import {test} from 'node:test';
import assert from 'node:assert/strict';
import {ARM_FRONT,movePreview,previewGround} from './terrain_preview.js';

const terrain=JSON.parse(readFileSync(new URL('../gazebo/terrain/mdrs/practice.json',import.meta.url)));
test('survey origin stays at zero and the real western approach gains elevation',()=>{
  assert.equal(ARM_FRONT,-1);
  assert.equal(previewGround(terrain,0,0),0);
  assert.ok(previewGround(terrain,-48,0)>5.5);
  const [xs,ys]=terrain.local_axes_cm;
  for(const row of [1,30,57]){
    for(const col of [2,30,56]){
      assert.equal(previewGround(terrain,xs[col]/100,ys[row]/100),terrain.local_heights_cm[row][col]/100);
    }
  }
});
test('offline preview cannot tunnel through the central practice rock',()=>{
  const [x,y]=movePreview(terrain,0,0,-22,0);
  assert.ok(x<-4&&x>-7,[x,y]);
  assert.equal(y,0);
  assert.ok(movePreview(terrain,x,y,1,0)[0]>x);
  const [sx,sy]=movePreview(terrain,0,0,0,4.8);
  assert.ok(movePreview(terrain,sx,sy,-12,0)[0]<-11.9);
});
test('browser ignores movements outside the surveyed near-grid',()=>{
  const [x]=movePreview(terrain,0,0,70,0);
  assert.ok(x>55&&x<60);
});
