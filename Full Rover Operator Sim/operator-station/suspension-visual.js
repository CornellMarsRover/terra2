import * as T from 'three';
import rig from '../gazebo/suspension_fourbar_reference.json' with {type:'json'};
import faces from './suspension-cad-faces.json' with {type:'json'};

const rows=rig.profile;
export function shockLength(bump) {
  const q=Math.min(rig.q_max_m,Math.max(rig.q_min_m,bump));
  let i=1;
  while(rows[i][0]<q) i++;
  const [a,y0,r0]=rows[i-1], [b,y1,r1]=rows[i], d=b-a, t=(q-a)/d;
  return y0+t*(-d*r0+t*(3*(y1-y0)+d*(2*r0+r1)+t*(2*(y0-y1)-d*(r0+r1))));
}

const {lowerInner:A,upperInner:B,lowerOuter:C,upperOuter:D,topEye:E,bottomEye:F}=rig.joints;
const sub=([x,y],[u,v])=>[x-u,y-v];
const add=([x,y],[u,v])=>[x+u,y+v];
const angle=([x,y])=>Math.atan2(y,x);
const norm=v=>Math.hypot(...v);
const spin=([x,y],t)=>[x*Math.cos(t)-y*Math.sin(t),x*Math.sin(t)+y*Math.cos(t)];
const AF=sub(F,A),AE=sub(E,A),u0=sub(D,B), AC=sub(C,A);
const [af,ae,r,u]=[AF,AE,sub(D,C),u0].map(norm);
export function linkage(bump) {
  const length=shockLength(bump);
  const lower=angle(AE)-Math.acos(Math.min(1,Math.max(-1,(af*af+ae*ae-length*length)/(2*af*ae))))-angle(AF);
  const cb=sub(add(A,spin(AC,lower)),B), c=norm(cb);
  const upper=angle(cb)+Math.acos(Math.min(1,Math.max(-1,(u*u+c*c-r*r)/(2*u*c))))-angle(u0);
  return {lower,upper,bottom:add(A,spin(AF,lower)),length};
}

const up=new T.Vector3(0,0,1), asV=(x,y,z)=>new T.Vector3(x,y,z);
const barrelMat=new T.MeshStandardMaterial({color:0x343b42,roughness:.38,metalness:.48});
const rodMat=new T.MeshStandardMaterial({color:0xa6acb0,roughness:.30,metalness:.65});
const coilMat=new T.MeshStandardMaterial({color:0xc68554,roughness:.42,metalness:.40});
const tube=(radius,length)=>new T.CylinderGeometry(radius,radius,length,14).rotateX(Math.PI/2);
const barrel=tube(.013,.089), rod=tube(.0045,.099), seat=tube(.020,.005);
const eye=new T.TorusGeometry(.007,.003,7,18);
const seatOffset=.034, bottomOffset=.024;
const coilMin=rig.profile.at(-1)[1]-seatOffset-bottomOffset;
const coilMax=rig.profile[0][1]-seatOffset-bottomOffset;

function springGeometry(span) {
  class Coil extends T.Curve {
    getPoint(t,v=new T.Vector3()) {
      const a=16*Math.PI*t;
      return v.set(.019*Math.cos(a),.019*Math.sin(a),span*t);
    }
  }
  return new T.TubeGeometry(new Coil(),112,.0025,7,false);
}
const spring=springGeometry(coilMin), extended=springGeometry(coilMax);
spring.morphAttributes.position=[extended.attributes.position];
spring.morphAttributes.normal=[extended.attributes.normal];
spring.boundingSphere=new T.Sphere(asV(0,0,coilMax/2),coilMax/2+.023);

function shock(top, pivotAxis) {
  const group=new T.Group(), coil=new T.Mesh(spring,coilMat);
  const mesh=(geo,mat,z)=>{const m=new T.Mesh(geo,mat);m.position.z=z;group.add(m);return m;};
  mesh(barrel,barrelMat,.053);
  mesh(seat,barrelMat,seatOffset);
  const shaft=mesh(rod,rodMat,0), lowerSeat=mesh(seat,barrelMat,0);
  const upperEye=mesh(eye,barrelMat,0), lowerEye=mesh(eye,barrelMat,0);
  coil.position.z=seatOffset; group.add(coil); group.position.copy(top);
  const axis=asV(), normal=asV();
  return {group,pose(end,length) {
    group.quaternion.setFromUnitVectors(up,axis.copy(end).sub(top).normalize());
    normal.copy(pivotAxis).applyQuaternion(group.quaternion.clone().invert());
    upperEye.quaternion.setFromUnitVectors(up,normal);
    lowerEye.quaternion.copy(upperEye.quaternion);
    shaft.position.z=length-.054;
    lowerSeat.position.z=length-bottomOffset;
    lowerEye.position.z=length;
    coil.morphTargetInfluences[0]=(length-bottomOffset-seatOffset-coilMin)/(coilMax-coilMin);
  }};
}

export function makeSuspension(root, wheels, names, corners) {
  const [fx,fy]=corners.front_left.steer_xyz;
  const a=rig.projection_rad, px=Math.cos(a),py=Math.sin(a), lateral=-py*fx+px*fy;
  const rigs=Object.fromEntries(names.map((name,i)=>{
    const xSign=name.startsWith('rear')?-1:1, ySign=name.endsWith('right')?-1:1;
    const [cx,cy]=corners[name].steer_xyz;
    const lift=([p,z])=>asV(cx+xSign*(px*p-py*lateral-fx),cy+ySign*(py*p+px*lateral-fy),z);
    const pivotAxis=asV(ySign*py,-xSign*px,0);
    const damper=shock(lift(E),pivotAxis);root.add(damper.group);
    const parts={lower:new T.Group(),upper:new T.Group(),upright:new T.Group()};
    const lower=lift(A),upper=lift(B), pivot=(group,point,t)=>{
      group.quaternion.setFromAxisAngle(pivotAxis,t);
      group.position.copy(point).sub(point.clone().applyQuaternion(group.quaternion));
    };
    for(const group of Object.values(parts)) root.add(group);
    let previous;
    wheels[i].poseSuspension=bump=>{
      if(bump===previous)return;
      previous=bump;
      const p=linkage(bump);
      damper.pose(lift(p.bottom),p.length);
      pivot(parts.lower,lower,p.lower);pivot(parts.upper,upper,p.upper);
      parts.upright.position.z=bump;
    };
    wheels[i].poseSuspension(0);
    return [name,parts];
  }));
  return function mountCad(source,material) {
    // Face windows are half-open in the welded DRV-0706 OBJ, same export as the workbench.
    const mesh=source.children[0], {position,normal}=mesh.geometry.attributes;
    if(source.children.length!==1||position.count!==328960*3)throw Error('Suspension CAD face map no longer matches the export');
    const claimed=new Uint8Array(position.count/3);
    const chunks=(windows,owner)=>{
      const count=windows.reduce((sum,[from,to])=>sum+to-from,0)*9;
      const points=new Float32Array(count),normals=new Float32Array(count);
      let offset=0;
      for(const [from,to] of windows){
        points.set(position.array.subarray(from*9,to*9),offset);
        normals.set(normal.array.subarray(from*9,to*9),offset);
        offset+=(to-from)*9;
      }
      const geo=new T.BufferGeometry();
      geo.setAttribute('position',new T.BufferAttribute(points,3));
      geo.setAttribute('normal',new T.BufferAttribute(normals,3));
      owner.add(new T.Mesh(geo,material));
    };
    for(const [corner,parts] of Object.entries(faces)){
      for(const [name,windows] of Object.entries(parts)){
        for(const [from,to] of windows)claimed.fill(1,from,to);
        if(name!=='shock')chunks(windows,rigs[corner][name]);
      }
    }
    const fixed=[];
    for(let i=0;i<claimed.length;){
      if(claimed[i]){i++;continue;}
      const from=i++;
      while(i<claimed.length&&!claimed[i])i++;
      fixed.push([from,i]);
    }
    chunks(fixed,root);
    mesh.geometry.dispose();
  };
}
