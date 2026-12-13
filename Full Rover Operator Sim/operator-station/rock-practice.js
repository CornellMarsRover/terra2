import {Vector3 as V,Quaternion,Matrix4,Box3,Triangle} from 'three';
import {ConvexHull} from 'three/addons/math/ConvexHull.js';
import geometry from '../0596 arm/arm_0596_description/meshes/arm_0610_contact/geometry.json' with {type:'json'};
import cad from './end-effector-floor-hulls.json' with {type:'json'};

const wristHinge=new V(...geometry.head_pivot_wrist_m);
const wristHeadAxis=new V(...geometry.head_axis_wrist).normalize();
const wristSide=new V(...geometry.axes_flange.map(r=>r[1])).normalize();
const wristNose=new V(...geometry.axes_flange.map(r=>r[0])).normalize();
const wristRotation=new Quaternion().setFromRotationMatrix(new Matrix4().makeBasis(
  wristSide,wristNose,wristSide.clone().cross(wristNose)));
const wristPad=new V(...geometry.origin_m).addScaledVector(wristNose,.07104);
const cadHousing=['base','head'].map(part=>{
  const points=cad[part].map(p=>new V(...p));
  const faces=new ConvexHull().setFromPoints(points).faces.map(f=>({
    normal:f.normal,constant:f.constant,
    triangle:new Triangle(f.edge.head().point,f.edge.next.head().point,f.edge.prev.head().point)
  }));
  return {bounds:new Box3().setFromPoints(points),faces};
});

function housingContact({bounds,faces},point,radius){
  if(bounds.distanceToPoint(point)>radius)return null;
  let outside=-Infinity, normal, best=Infinity;
  const nearest=new V(), closest=new V();
  for(const face of faces){
    const signed=face.normal.dot(point)-face.constant;
    if(signed>outside){outside=signed;normal=face.normal;}
    if(signed>radius)return null;
    // An exterior closest point must be on a visible face.
    if(signed>0){
      face.triangle.closestPointToPoint(point,nearest);
      const distance=nearest.distanceToSquared(point);
      if(distance<best){best=distance;closest.copy(nearest);}
    }
  }
  if(outside<=0)return {normal:normal.clone(),distance:outside};
  if(best>radius*radius)return null;
  return {normal:point.clone().sub(closest).normalize(),distance:Math.sqrt(best)};
}

// XYZ in the arm practice scene, Z up. Radii are fallback contact proxies.
const layout = [[.53,-.19,.018],[.60,-.045,.022],[.50,.13,.024]];
const face = {min:[-.0244,-.0191],max:[.0244,.0191],thickness:.008};
const clamp = (x,lo,hi) => Math.max(lo,Math.min(hi,x));
const ALIGN_TOLERANCE=.005, RELEASE_CLEARANCE=.004;
const up=new V(0,0,1);
const initialRotation=i=>new Quaternion().setFromAxisAngle(up,.43+i*.67).toArray();

export function createRockPractice({groundZ=-.45}={}) {
  const rocks=layout.map(([x,y,radius],i)=>({position:[x,y,groundZ+radius],radius,held:false,quaternion:initialRotation(i)}));
  const velocity=rocks.map(()=>0);
  let held=-1, previousOpening=NaN, offset=null, stops=null, relativeRotation=null;

  function reset() {
    rocks.forEach((rock,i)=>{
      rock.position.splice(0,3,layout[i][0],layout[i][1],groundZ+rock.radius);
      rock.held=false; rock.quaternion=initialRotation(i);
    });
    velocity.fill(0);
    held=-1; previousOpening=NaN; offset=null; stops=null; relativeRotation=null;
  }

  function step({center,axis,approach,openingM,dt,support,headRad=0,padFaces=[face,face]}) {
    if (![center,axis,approach].every(v=>v?.length===3 && v.every(Number.isFinite)) ||
        !Number.isFinite(openingM) || openingM<0 || !Number.isFinite(dt) || dt<0) return;
    const grip=new V(...center), side=new V(...axis).normalize(), nose=new V(...approach);
    nose.addScaledVector(side,-nose.dot(side)).normalize();
    if(side.lengthSq()<.99 || nose.lengthSq()<.99)return;
    const across=side.clone().cross(nose);
    const toolRotation=new Quaternion().setFromRotationMatrix(new Matrix4().makeBasis(side,nose,across));
    const hingeRotation=new Quaternion().setFromAxisAngle(wristHeadAxis,Number.isFinite(headRad)?headRad:0);
    const worldHead=toolRotation.clone().multiply(wristRotation.clone().invert());
    const worldWrist=worldHead.clone().multiply(hingeRotation.clone().invert());
    const inverseHead=worldHead.clone().invert(),inverseWrist=worldWrist.clone().invert();
    const padInWrist=wristPad.clone().sub(wristHinge).applyQuaternion(hingeRotation).add(wristHinge);
    const relative=position=>{
      const delta=new V(...position).sub(grip);
      return [delta.dot(side),delta.dot(nose),delta.dot(across)];
    };
    const worldVector=([x,y,z])=>side.clone().multiplyScalar(x).addScaledVector(nose,y).addScaledVector(across,z);
    const extents=(rock,direction)=>{
      const value=support?.(rock,direction.toArray());
      return value?.length===2 && value.every(x=>Number.isFinite(x)&&x>=0)?value:[rock.radius,rock.radius];
    };
    if(held>=0 && openingM>2*Math.max(...stops)+RELEASE_CLEARANCE){
      rocks[held].held=false;
      held=-1; offset=null; stops=null; relativeRotation=null;
    }
    const half=openingM*.5;
    if(held<0 && openingM<previousOpening){
      for(const [i,rock] of rocks.entries()){
        const p=relative(rock.position), [lateral,along,cross]=p;
        const [lo,hi]=extents(rock,side);
        const negative=lo-lateral, positive=hi+lateral;
        // Both opposing finite faces must reach the rock during a new close.
        if(Math.abs(lateral)<=ALIGN_TOLERANCE && negative>0 && positive>0 &&
           half<=Math.min(negative,positive) && previousOpening*.5>Math.min(negative,positive) &&
           padFaces.every(({min,max})=>along>=min[0]&&along<=max[0]&&cross>=min[1]&&cross<=max[1])){
          held=i; offset=p; stops=[negative,positive];
          relativeRotation=toolRotation.clone().invert().multiply(new Quaternion().fromArray(rock.quaternion));
          rock.held=true; velocity[i]=0;
          break;
        }
      }
    }
    previousOpening=openingM;
    dt=Math.min(dt,.05);
    for(const [i,rock] of rocks.entries()){
      if(i===held)rock.quaternion=toolRotation.clone().multiply(relativeRotation).toArray();
      const floor=groundZ+extents(rock,up)[0];
      if(i===held){
        const p=grip.clone().add(worldVector(offset));
        rock.position.splice(0,3,p.x,p.y,Math.max(floor,p.z));
        continue;
      }
      if(rock.position[2]<floor)rock.position[2]=floor;
      if(rock.position[2]>floor){
        rock.position[2]=Math.max(floor,rock.position[2]+velocity[i]*dt-4.905*dt*dt);
        velocity[i]=rock.position[2]>floor?velocity[i]-9.81*dt:0;
      }
      const applyContact=(direction,distance,fallback)=>{
        const depth=extents(rock,direction)[0]-distance;
        if(depth<=.00015)return;
        let move=depth;
        if(direction.z<0 && rock.position[2]+direction.z*depth<floor){
          const horizontal=Math.hypot(direction.x,direction.y);
          if(horizontal>.05){direction.setZ(0).divideScalar(horizontal);move=depth/horizontal;}
          else {
            // A downward face cannot drive a loose grounded rock into the floor.
            direction.copy(side).setZ(0);
            if(direction.lengthSq()<.01)direction.copy(nose).setZ(0);
            direction.normalize().multiplyScalar(fallback);
          }
        }
        direction.multiplyScalar(Math.min(move,rock.radius));
        rock.position[0]+=direction.x;
        rock.position[1]+=direction.y;
        rock.position[2]=Math.max(floor,rock.position[2]+direction.z);
      };
      // shortcut: individually rigid CAD envelopes, not a concave/friction solver.
      for(const [part,hull] of cadHousing.entries()){
        const moving=part!==0;
        const p=new V(...rock.position).sub(grip).applyQuaternion(moving?inverseHead:inverseWrist)
          .add(moving?wristPad:padInWrist);
        const hit=housingContact(hull,p,2*rock.radius);
        if(hit)applyContact(hit.normal.applyQuaternion(moving?worldHead:worldWrist),hit.distance,1);
      }
      for(const [j,{min,max,thickness}] of padFaces.entries()){
        const p=relative(rock.position);
        const nearest=[clamp(p[0],j?half:-half-thickness,j?half+thickness:-half),
          clamp(p[1],min[0],max[0]),clamp(p[2],min[1],max[1])];
        const delta=worldVector(p.map((x,k)=>x-nearest[k]));
        const distance=delta.length();
        if(distance>2*rock.radius)continue; // All rendered rock vertices are inside this bound.
        const direction=distance>1e-8?delta.divideScalar(distance):worldVector([j?1:-1,0,0]);
        applyContact(direction,distance,j?1:-1);
      }
    }
  }

  return {rocks,reset,step,jawStops:()=>stops?.slice()??null,graspOpeningM:()=>stops?stops[0]+stops[1]:null};
}
