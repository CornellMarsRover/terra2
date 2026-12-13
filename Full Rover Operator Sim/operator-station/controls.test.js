import test from 'node:test';
import assert from 'node:assert/strict';
import {advanceRoll, moduleNames, roverGeometry, createController, idle, limits, stick, swerve, wheelPositions} from './controls.js';
const pad=(axes=[0,0,0,0],pressed=[],mapping='standard')=>({index:0,axes,mapping,buttons:Array.from({length:17},(_,i)=>({pressed:pressed.includes(i)}))});
const near=(a,b)=>assert.ok(Math.abs(a-b)<1e-8,`${a} != ${b}`);
test('diagonal sticks cap the combined magnitude and neutral drift is ignored',()=>{
  assert.deepEqual(stick(.05,.06),[0,0]);near(Math.hypot(...stick(1,1)),1);
});
test('DualShock drive signs and independent yaw',()=>{
  const c=createController();c.update(pad());c.update(pad());
  const {out}=c.update(pad([-.5,-.5,1,1]));
  assert.ok(out.x>0&&out.y>0);assert.equal(out.w,-limits.yaw);assert.equal(out.grip,0);
});
test('L1 toggles once, locks until neutral, then applies all arm channels',()=>{
  const c=createController();c.update(pad());c.update(pad());
  let r=c.update(pad([0,-1,0,0],[4]));assert.equal(r.mode,'arm');assert.deepEqual(r.out,idle());
  assert.equal(c.update(pad([0,0,0,0],[4])).mode,'arm');
  assert.deepEqual(c.update(pad([0,-1,0,0])).out,idle());
  c.update(pad());
  r=c.update(pad([-1,-1,1,-1],[6,15]));
  assert.ok(r.out.dx>0&&r.out.dy>0&&r.out.dz>0&&r.out.roll>0&&r.out.forearm>0&&r.out.grip>0);
  assert.equal(r.out.w,0);
  r=c.update(pad([1,1,-1,1],[7,14]));
  assert.ok(r.out.dx<0&&r.out.dy<0&&r.out.dz<0&&r.out.roll<0&&r.out.forearm<0&&r.out.grip<0);
});
test('right-stick height does not grip; analog triggers do not move the arm',()=>{
  const c=createController();c.setMode('arm');c.update(pad());c.update(pad());
  const up=c.update(pad([0,0,0,-1])).out,down=c.update(pad([0,0,0,1])).out;
  near(up.dz,limits.arm);near(down.dz,-limits.arm);
  assert.equal(up.grip,0);assert.equal(down.grip,0);
  const sample=pad([0,0,0,0],[12]);
  sample.buttons[6]={value:.525,pressed:true};
  let out=c.update(sample).out;near(out.grip,.5*limits.grip);near(out.dz,0);
  sample.buttons[7]={value:.525,pressed:true};
  assert.equal(c.update(sample).out.grip,0);
  sample.buttons[6]={value:.04,pressed:false};
  near(c.update(sample).out.grip,-.5*limits.grip);
});
test('a straight height jog ignores side play below the wrist roll dead zone',()=>{
  const c=createController();c.setMode('arm');c.update(pad());c.update(pad());
  const down=c.update(pad([0,0,.12,.38])).out;
  assert(down.dz<0);
  assert.equal(down.roll,0);
  const roll=c.update(pad([0,0,.45,.10])).out;
  near(roll.dz,0);
  assert(roll.roll>0);
});
test('Arm stays locked until both triggers are released after switching modes',()=>{
  const c=createController();c.update(pad());c.update(pad());
  assert.equal(c.update(pad([0,0,0,0],[4,6,7])).mode,'arm');
  assert.equal(c.update(pad([0,0,0,0],[6,7])).locked,true);
  assert.equal(c.update(pad([0,0,0,0],[7])).locked,true);
  assert.equal(c.update(pad()).locked,false);
  near(c.update(pad([0,0,0,0],[7])).out.grip,-limits.grip);
});
test('blur, disconnect, and unsupported mappings suppress output',()=>{
  const c=createController();c.update(pad());c.update(pad());
  assert.ok(c.update(pad([0,-1,0,0])).out.x>0);
  assert.deepEqual(c.update(pad([0,-1,0,0]),false).out,idle());
  assert.deepEqual(c.update(null).out,idle());
  assert.deepEqual(c.update(pad([0,-1,0,0],[],'' )).out,idle());
  assert.deepEqual(c.update(pad([0,-1,0,0])).out,idle());
});
test('wheel vectors match translation plus yaw, with uniform saturation',()=>{
  const input={x:1,y:.6,w:1.2};const {modules,scale}=swerve(input);
  assert.ok(scale<1);
  modules.forEach(({angle,speed},i)=>{
    const [px,py]=wheelPositions[i];
    near(Math.cos(angle)*speed,(input.x-input.w*py)*scale);
    near(Math.sin(angle)*speed,(input.y+input.w*px)*scale);
  });
  assert.ok(swerve({x:-1,y:0,w:0}).modules.every(x=>x.speed<0&&Math.abs(x.angle)<1e-8));
  assert.deepEqual(swerve(idle(),[.1,.2,.3,.4]).modules.map(x=>x.angle),[.1,.2,.3,.4]);
});

test('wheel roll follows signed distance at each CAD radius and holds when stopped', () => {
  const initial = swerve(idle()).modules;
  const reverse = swerve({...idle(), x:-1}).modules;
  const rolling = advanceRoll(reverse, initial, 0.04);
  const stopped = advanceRoll(initial, rolling, 0.04);
  rolling.forEach((wheel, i) => {
    near(wheel.angle, 0);
    near(wheel.roll, -0.04 / roverGeometry.corners[moduleNames[i]].radius);
    near(stopped[i].roll, wheel.roll);
  });
});
