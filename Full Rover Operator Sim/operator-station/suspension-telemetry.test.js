import test from 'node:test';
import assert from 'node:assert/strict';
import {mergeSuspension} from './suspension-telemetry.js';

test('missing and partial feedback hold the last physical wheel pose',()=>{
  assert.equal(mergeSuspension(null,null),null);
  const measured={travel_m:[.027,-.009,.04,0]};
  assert.equal(mergeSuspension(null,measured),measured);
  for(const sample of [null,{},{travel_m:[.02,0,0]},{travel_m:[.02,0,NaN,0]}]){
    assert.equal(mergeSuspension(measured,sample),measured);
  }
  const next={travel_m:[0,0,0,0]};
  assert.equal(mergeSuspension(measured,next),next);
});