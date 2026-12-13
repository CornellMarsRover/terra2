import roverGeometry from '../drives/rover_base_description/rover_base.json' with {type: 'json'};

export {roverGeometry};
export const moduleNames = ['front_left', 'front_right', 'rear_left', 'rear_right'];
export const wheelPositions = moduleNames.map(name => roverGeometry.corners[name].steer_xyz.slice(0, 2));
const radii = moduleNames.map(name => roverGeometry.corners[name].radius);

export const limits = {speed: 1.25, yaw: 1.4, arm: 0.14, roll: 0.85, grip: 0.65};
export const idle = () => ({x:0,y:0,w:0,dx:0,dy:0,dz:0,roll:0,forearm:0,grip:0});
export const clamp = (v,a,b) => Math.min(b,Math.max(a,v));
export const wrap = a => Math.atan2(Math.sin(a),Math.cos(a));


export function stick(x,y,d=.14) {
  const n=Math.hypot(x,y);
  if (!Number.isFinite(n) || n<=d) return [0,0];
  const factor=(Math.min(1,n)-d)/((1-d)*n);
  return [x*factor,y*factor];
}

export function createController() {
  let mode='drive', previous=false, seen=null, locked=true;
  return {
    setMode(next) { if (next!==mode) { mode=next; locked=true; } },
    stop() { locked=true; },
    update(pad,enabled=true) {
      const out=idle();
      if (!pad || pad.mapping!=='standard' || !enabled) {
        seen=null; locked=true; return {mode,out,locked};
      }
      const button=i=>Boolean(pad.buttons?.[i]?.pressed);
      const trigger=i=>{
        const value=pad.buttons?.[i]?.value;
        return Number.isFinite(value)?clamp((value-.05)/.95,0,1):+button(i);
      };
      const open=trigger(6),close=trigger(7);
      const fresh=seen!==pad.index;
      if (fresh) { seen=pad.index; previous=button(4); locked=true; }
      const [lx,ly]=stick(pad.axes[0],pad.axes[1]);
      const [rx,ry]=stick(pad.axes[2],pad.axes[3]);
      if (button(4) && !previous) { mode=mode==='drive'?'arm':'drive'; locked=true; }
      previous=button(4);
      if (locked && !fresh && !previous && !lx && !ly && !rx && !ry &&
          ![12,13,14,15].some(button) && (mode!=='arm'||(!open&&!close))) locked=false;
      if (!locked && mode==='drive') Object.assign(out,{x:-ly*limits.speed,y:-lx*limits.speed,w:-stick(pad.axes[2],0)[0]*limits.yaw});
      if (!locked && mode==='arm') {
        // Height and roll command different joints. Give each axis its own dead zone.
        const armRoll=stick(pad.axes[2],0)[0],armZ=stick(0,pad.axes[3])[1];
        Object.assign(out,{
          dx:-ly*limits.arm,dy:-lx*limits.arm,dz:-armZ*limits.arm,
          roll:armRoll*limits.roll,forearm:(+button(15)-+button(14))*limits.roll,grip:(open-close)*limits.grip,
        });
      }
      return {mode,out,locked};
    },
  };
}

export function swerve({x,y,w}, previous=[0,0,0,0]) {
  const modules=wheelPositions.map(([px,py],i)=>{
    const vx=x-w*py,vy=y+w*px;
    let speed=Math.hypot(vx,vy), angle=previous[i];
    if (speed>1e-6) {
      angle=Math.atan2(vy,vx);
      if (Math.abs(wrap(angle-previous[i]))>Math.PI/2) { angle=wrap(angle+Math.PI); speed=-speed; }
    }
    return {angle,speed};
  });
  const scale=Math.min(1, limits.speed/Math.max(1e-6,...modules.map(m=>Math.abs(m.speed))));
  return {modules:modules.map(m=>({...m,speed:m.speed*scale})),scale};
}

// Roll is integrated by the motion model, independently of the display frame rate.
export function advanceRoll(modules, previous, dt) {
  return modules.map((wheel, i) => ({
    ...wheel,
    roll: wrap((previous[i].roll ?? 0) + wheel.speed * dt / radii[i]),
  }));
}
