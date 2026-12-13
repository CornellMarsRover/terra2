import {Vector3, Quaternion} from 'three';
import {clamp} from './controls.js';

const MAX=Math.PI; // Preview bounds, not hardware limits.
const SHOULDER=1;
export function jointBounds(chain) {
  const {axis,frame}=chain[SHOULDER];
  // Align the shoulder-to-elbow vector as close as possible to base +Z.
  // The base yaw rotates about Z, so it doesn't affect this calculation.
  const project=v=>v.addScaledVector(axis,-v.dot(axis)).normalize();
  const link=project(chain[SHOULDER+1].offset.clone());
  const up=project(new Vector3(0,0,1).applyQuaternion(frame.clone().invert()));
  const vertical=Math.atan2(axis.dot(link.clone().cross(up)),link.dot(up));
  return chain.map((_,i)=>i===SHOULDER
    ? {zero:vertical,min:vertical-Math.PI/2,max:vertical+Math.PI/2}
    : {zero:0,min:-MAX,max:MAX});
}
const keep=[0,1,2,4]; // joints 4 and 6 have dedicated roll controls
function solveLinear(a,b) {
  const n=b.length,m=a.map((row,i)=>[...row,b[i]]);
  for(let k=0;k<n;k++){
    let pick=k;
    for(let i=k+1;i<n;i++) if(Math.abs(m[i][k])>Math.abs(m[pick][k])) pick=i;
    [m[k],m[pick]]=[m[pick],m[k]];
    const d=m[k][k];
    for(let j=k;j<=n;j++) m[k][j]/=d;
    for(let i=0;i<n;i++) if(i!==k){const f=m[i][k];for(let j=k;j<=n;j++)m[i][j]-=f*m[k][j];}
  }
  return m.map(row=>row[n]);
}

export function fk(chain,q,tool=null,includeFrames=false) {
  const point=new Vector3(), orientation=new Quaternion(), axes=[],pivots=[],frames=[];
  chain.forEach(({offset,frame,axis},i)=>{
    point.add(offset.clone().applyQuaternion(orientation));
    orientation.multiply(frame);
    pivots.push(point.clone()); axes.push(axis.clone().applyQuaternion(orientation));
    orientation.multiply(new Quaternion().setFromAxisAngle(axis,q[i]));
    if(includeFrames)frames.push(orientation.clone());
  });
  if(tool)point.add(tool.clone().applyQuaternion(orientation));
  return {point,pivots,axes,orientation,frames};
}

export function stepIK(chain,q,delta,roll=0,forearm=0,bounds=jointBounds(chain),tool=null) {
  const bound=(value,i)=>clamp(value,bounds[i].min,bounds[i].max);
  const start=q.map(bound);
  const target=fk(chain,start,tool).point.add(delta);
  const distance=delta.length();
  // A fixed 0.4 mm convergence threshold ate every frame of slow jogs.
  const tolerance=distance>0 ? Math.max(1e-7,Math.min(.0004,.05*distance)) : .0004;
  const maxError=distance>0 ? Math.min(.004,.8*distance) : .004;
  const out=start.slice();
  out[3]=bound(out[3]+forearm,3);
  out[5]=bound(out[5]+roll,5);
  for(let i=0;i<16;i++){
    const {point,pivots,axes}=fk(chain,out,tool);
    const err=target.clone().sub(point);
    if(err.length()<tolerance) break;
    const cols=keep.map(j=>axes[j].clone().cross(point.clone().sub(pivots[j])).toArray());
    const a=[0,1,2].map(r=>[0,1,2].map(c=>cols.reduce((s,v)=>s+v[r]*v[c],r===c?.003:0)));
    const x=solveLinear(a,err.toArray());
    keep.forEach((j,k)=>{out[j]=bound(out[j]+clamp(cols[k].reduce((s,v,n)=>s+v*x[n],0),-.12,.12),j);});
  }
  const error=fk(chain,out,tool).point.distanceTo(target);
  if (error>maxError) {
    // Keep manual roll available even at the edge of the Cartesian workspace.
    const rolls=start.slice(); rolls[3]=out[3]; rolls[5]=out[5];
    return {q:rolls,limited:true};
  }
  return {q:out,limited:false};
}

// Translation and rotation share one damped solve; infeasible targets fail closed.
export function jogWithAttitude(chain,q,delta,attitude,bounds,tool){
  const out=q.slice(),target=fk(chain,q,tool).point.add(delta),weight=.28;
  const tolerance=Math.max(.00001,Math.min(.00035,delta.length()*.12));
  for(let iter=0;iter<=12;iter++){
    const {point,orientation,pivots,axes}=fk(chain,out,tool);
    const error=target.clone().sub(point);
    const turn=attitude.clone().multiply(orientation.invert()).normalize();
    if(turn.w<0)turn.set(-turn.x,-turn.y,-turn.z,-turn.w);
    const spin=new Vector3(turn.x,turn.y,turn.z);
    const sine=spin.length();
    if(sine>1e-10)spin.multiplyScalar(2*Math.atan2(sine,turn.w)/sine);
    if(error.length()<=tolerance&&spin.length()<.0015)return {q:out,limited:false};
    if(iter===12)break;
    const cols=axes.map((axis,i)=>[...axis.clone().cross(point.clone().sub(pivots[i])).toArray(),
      ...axis.clone().multiplyScalar(weight).toArray()]);
    const m=cols.map((a,i)=>cols.map((b,j)=>a.reduce((sum,v,k)=>sum+v*b[k],i===j?.000015:0)));
    const residual=[...error.toArray(),...spin.multiplyScalar(weight).toArray()];
    const increments=solveLinear(m,cols.map(col=>col.reduce((sum,v,i)=>sum+v*residual[i],0)));
    increments.forEach((d,i)=>out[i]=clamp(out[i]+clamp(d,-.08,.08),bounds[i].min,bounds[i].max));
  }
  return {q:q.slice(),limited:true};
}

export function toolReactionTorques(chain,q,tool,upwardForce){
  const {point,axes,pivots}=fk(chain,q,tool);
  // Motor torque resisting an upward tool reaction, in the joint sign convention.
  return axes.map((axis,i)=>-upwardForce*axis.clone().cross(point.clone().sub(pivots[i])).z);
}

// Estimate per-link gravity using the Gazebo preview mass/COM table, compose_model.py.
const practiceLinkMasses=[
  [2,0,0,.06],[3,-.04,.01,.17],[1.7,.03,0,.05],
  [2.3,.13,0,.04],[1.1,.06,0,0],[.6,0,0,0],
];
export function armGravityTorques(chain,q,tool,carryingRock){
  const {point,pivots,axes,frames}=fk(chain,q,tool,true);
  const links=practiceLinkMasses.map(([m,x,y,z],i)=>[m,new Vector3(x,y,z).applyQuaternion(frames[i]).add(pivots[i])]);
  // 0.8 kg head + 0.11 kg per jaw from the provisional gripper profile.
  links.push([1.02+(carryingRock ? .15 : 0),point]);
  return axes.map((axis,i)=>links.slice(i).reduce((sum,[mass,com])=>
    sum+9.81*mass*axis.clone().cross(com.clone().sub(pivots[i])).z,0));
}

export function floorPressure(previous,approach,contact,targetN,dt){
  const effort=contact?Math.max(0,approach):0;
  const desired=Math.min(targetN,effort*480);
  return previous+(desired-previous)*(1-Math.exp(-dt/.045));
}
