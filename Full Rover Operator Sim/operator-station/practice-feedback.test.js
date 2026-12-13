import assert from 'node:assert/strict';
import {test} from 'node:test';
import {contactRumble} from './contact.js';
import {practiceGripLoad,practiceImpact} from './practice-feedback.js';

test('a held rock loads only when the jaws press into it; load scales and releases',()=>{
  assert.equal(practiceGripLoad(null,0),null);
  assert.equal(practiceGripLoad(.040,.6),null);
  const light=practiceGripLoad(.040,.3),firm=practiceGripLoad(.040,0);
  assert.ok(light.force_n>0&&firm.force_n>light.force_n);
  assert.ok(firm.current_a>light.current_a&&firm.rumble>light.rumble);
  assert.equal(practiceGripLoad(.088,0).current_a,4);
  assert.equal(practiceGripLoad(.040,1),null);
});

test('impact favors the strong motor, scales with speed, expires and clears',()=>{
  const hits=practiceImpact(),effects=[];
  const pad={vibrationActuator:{playEffect:(_,e)=>effects.push(e)}};
  const output=contactRumble();
  output.update(0,pad,practiceGripLoad(.04,0),true);
  hits.strike(15,.02);
  const slow=hits.sample(15);
  output.update(15,pad,slow,true);
  assert.ok(effects[0].weakMagnitude>effects[0].strongMagnitude);
  assert.ok(effects[1].strongMagnitude>effects[1].weakMagnitude);
  hits.strike(130,.22);
  assert.ok(hits.sample(130).rumble>slow.rumble);
  assert.equal(hits.sample(255),null);
  hits.strike(300,.05);hits.clear();
  assert.equal(hits.sample(300),null);
});
