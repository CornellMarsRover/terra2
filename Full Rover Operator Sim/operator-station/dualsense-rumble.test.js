import assert from 'node:assert/strict';
import {test} from 'node:test';
import {DUALSENSE_USB,dualSenseRumble,isDualSense} from './dualsense-rumble.js';

test('USB DualSense report activates only compatible rumble and can stop',async()=>{
  const output=[];
  const motor=dualSenseRumble({...DUALSENSE_USB,opened:true,collections:[{outputReports:[{reportId:2}]}],
    sendReport:(id,report)=>output.push([id,report])});
  await motor.playEffect('dual-rumble',{duration:450,strongMagnitude:1,weakMagnitude:.5});
  await motor.reset();
  assert.deepEqual(output.map(([id,r])=>[id,r.length,...r.slice(0,4)]),[[2,47,3,0,128,255],[2,47,3,0,0,0]]);
  assert(output.every(([,r])=>r.slice(4).every(v=>v===0)));
  await Promise.all([motor.playEffect('dual-rumble',{duration:300,strongMagnitude:1,weakMagnitude:1}),motor.reset()]);
  assert.equal(output.length,3);
  assert.deepEqual([...output[2][1].slice(0,4)],[3,0,0,0]);
  assert(isDualSense({id:'Wireless Controller (STANDARD GAMEPAD Vendor: 054c Product: 0ce6)'}));
  assert.throws(()=>dualSenseRumble({...DUALSENSE_USB,collections:[{outputReports:[{reportId:0x31}]}]}),/USB/);
});
