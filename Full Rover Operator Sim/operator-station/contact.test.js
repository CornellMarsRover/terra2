import assert from 'node:assert/strict';
import {test} from 'node:test';
import {contactRumble,supportsRumble,validContact} from './contact.js';

const sample={valid:true,force_n:7,current_a:.9,rumble:.5};
test('contact validity is fail closed',()=>{
  assert.equal(validContact(sample),true);
  for(const datum of [null,{}, {...sample,valid:false},{...sample,current_a:NaN},
                      {...sample,force_n:-1},{...sample,rumble:1.1},{...sample,rumble:'1'}]){
    assert.equal(validContact(datum),false);
  }
});

test('standard rumble tracks load, refreshes at limited rate, and stops on stale input',()=>{
  const played=[];let resets=0;
  const pad={vibrationActuator:{playEffect:(kind,options)=>played.push({kind,...options}),reset:()=>resets++}};
  assert.equal(supportsRumble(pad),true);
  const r=contactRumble();
  r.update(1,pad,sample,true);
  r.update(9,pad,sample,true);
  r.update(70,pad,sample,true);
  assert.equal(played.length,2);
  assert.equal(played[0].kind,'dual-rumble');
  assert.equal(played[0].weakMagnitude,.5);
  assert.ok(played[0].duration<=100);
  r.update(80,pad,{...sample,valid:false},true);
  r.update(120,pad,sample,false);
  assert.equal(resets,1);
  assert.equal(played.length,2);
  r.update(130,pad,sample,true);
  r.update(140,null,sample,true);
  assert.equal(resets,2);
});

test('fallback pulse is zeroed on stop and does not rearm implicitly',()=>{
  const played=[];
  const pad={hapticActuators:[{pulse:(...args)=>played.push(args)}]};
  const r=contactRumble();
  r.update(1,pad,sample,true);
  r.stop();
  r.update(100,pad,sample,false);
  assert.deepEqual(played,[[.5,95],[0,0]]);
  assert.equal(supportsRumble({hapticActuators:[]}),false);
});

test('fresh wrappers for one polled gamepad do not reset live rumble',()=>{
  let resets=0,plays=0;
  const onePad=()=>({index:0,id:'controller',vibrationActuator:{playEffect:()=>plays++,reset:()=>resets++}});
  const r=contactRumble();
  r.update(1,onePad(),sample,true);
  r.update(16,onePad(),sample,true);
  r.update(70,onePad(),sample,true);
  assert.deepEqual([plays,resets],[2,0]);
  r.update(75,null,null,false);
  assert.equal(resets,1);
});
