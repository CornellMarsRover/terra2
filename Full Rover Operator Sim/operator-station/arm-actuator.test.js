import test from 'node:test';
import assert from 'node:assert/strict';
import {createArmActuator} from './arm-actuator.js';

const zero=()=>Array(6).fill(0);
const v=(joint,value)=>zero().map((_,i)=>i===joint?value:0);
function run(actuator,targetQ,duration,extra={}){
  let state;
  for(let i=0;i<Math.round(duration*60);i++)state=actuator.step({targetQ,dt:1/60,...extra});
  return state;
}

test('bounded finite actuator settles rather than teleporting and respects joint stops',()=>{
  const arm=createArmActuator();
  const initial=arm.step({targetQ:v(1,.6),dt:1/60});
  assert.ok(initial.q[1]<.003);
  let peak=0;
  for(let i=0;i<180;i++)peak=Math.max(peak,Math.abs(arm.step({targetQ:v(1,.6),dt:1/60}).velocity[1]));
  assert.ok(peak>.5&&peak<=.85000001);
  assert.ok(Math.abs(arm.sample().q[1]-.6)<.006);
  const bounds=Array.from({length:6},()=>({min:-.5,max:.62}));
  const limited=run(arm,v(1,2),2,{bounds});
  assert.ok(limited.q[1]<=.620000001);
  assert.equal(limited.calibrated,false);
});

test('shoulder reversal has actual gearbox play and delayed quantized output feedback',()=>{
  const arm=createArmActuator();
  const down=run(arm,v(1,.35),2);
  const oldQ=down.q[1];
  const initialReverse=arm.step({targetQ:v(1,.08),dt:.016});
  assert.ok(initialReverse.motorQ[1]<down.motorQ[1]);
  assert.equal(initialReverse.q[1],oldQ);
  let last=initialReverse;
  for(let i=0;i<6;i++)last=arm.step({targetQ:v(1,.08),dt:.016});
  const lsb=2*Math.PI/8192;
  assert.equal(Math.round(last.encoderQ[1]/lsb)*lsb,last.encoderQ[1]);
  assert.ok(Math.abs(last.estimateQ[1]-last.q[1])<.015);
  assert.ok(last.encoderQ[1]>last.q[1]+.002);
  assert.notEqual(last.motorQ[1],last.q[1]);
});

test('constant load creates compliance, signed current, heat, and limited bus sag',()=>{
  const arm=createArmActuator();
  const loads=[18,37,22,6,5,4];
  const s=run(arm,zero(),12,{loadsNm:loads});
  assert.ok(s.q[1]<-.015);
  assert.ok(Math.abs(s.currentA[1]-37/8.8123)<.1);
  assert.ok(Math.abs(s.torqueNm[1]-37)<.4);
  assert.ok(Math.abs(s.disturbanceNm[1]-37)<.7);
  assert.ok(s.temperatureC[1]>25.1);
  assert.ok(s.busVolts<23.98&&s.busVolts>=14);
  const cold=run(createArmActuator(),zero(),12);
  assert.equal(cold.busVolts,24);
  assert.equal(cold.temperatureC[1],25);
});

test('constrain stops moving outputs but keeps electrical state; disabled path is immediate',()=>{
  const arm=createArmActuator();
  const loaded=run(arm,v(1,.65),1,{loadsNm:v(1,40)});
  const clipQ=loaded.q.slice();clipQ[1]=.4;
  const constrained=arm.constrain(clipQ);
  assert.equal(constrained.q[1],.4);
  assert.equal(constrained.velocity[1],0);
  assert.deepEqual(constrained.temperatureC,loaded.temperatureC);
  assert.deepEqual(constrained.currentA,loaded.currentA);
  assert.equal(arm.step({targetQ:zero(),dt:.1,enabled:false}).q[1],0);
  assert.ok(arm.step({targetQ:v(1,1),dt:.01}).q[1]<.002);
  const before=arm.sample();
  assert.deepEqual(arm.step({targetQ:[NaN],dt:1}),before);
});

test('one frame invokes the safety filter once after substeps',()=>{
  const arm=createArmActuator(), start=arm.sample().q;
  let calls=0;
  const clipped=arm.step({targetQ:v(1,.65),dt:.080,constrainQ:(target,previous)=>{
    calls++;
    assert.ok(target[1]>0);
    assert.deepEqual(previous,start);
    return start;
  }});
  assert.equal(calls,1);
  assert.deepEqual(clipped.q,start);
});


test('output encoder compensation reduces the settled error under shoulder load',()=>{
  const target=[0,.3,0,0,0,0],loads=[0,26,0,0,0,0];
  const run=outputFeedback=>{
    const p=createArmActuator(target);
    for(let i=0;i<240;i++)p.step({targetQ:target,dt:1/60,loadsNm:loads,outputFeedback});
    return Math.abs(p.sample().q[1]-target[1]);
  };
  const original=run(false),compensated=run(true);
  assert(original>.01&&compensated<.3*original,{original,compensated});
});
