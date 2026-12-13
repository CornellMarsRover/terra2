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
function solve3(a,b) {
  const m=a.map((row,i)=>[...row,b[i]]);
  for(let k=0;k<3;k++){
    let pick=k;
    for(let i=k+1;i<3;i++) if(Math.abs(m[i][k])>Math.abs(m[pick][k])) pick=i;
    [m[k],m[pick]]=[m[pick],m[k]];
    const d=m[k][k];
    for(let j=k;j<4;j++) m[k][j]/=d;
    for(let i=0;i<3;i++) if(i!==k){const f=m[i][k];for(let j=k;j<4;j++)m[i][j]-=f*m[k][j];}
  }
  return m.map(row=>row[3]);
}

export function fk(chain,q,tool=null) {
  const point=new Vector3(), orientation=new Quaternion(), axes=[],pivots=[];
  chain.forEach(({offset,frame,axis},i)=>{
    point.add(offset.clone().applyQuaternion(orientation));
    orientation.multiply(frame);
    pivots.push(point.clone()); axes.push(axis.clone().applyQuaternion(orientation));
    orientation.multiply(new Quaternion().setFromAxisAngle(axis,q[i]));
  });
  if(tool)point.add(tool.clone().applyQuaternion(orientation));
  return {point,pivots,axes,orientation};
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
    const x=solve3(a,err.toArray());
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
