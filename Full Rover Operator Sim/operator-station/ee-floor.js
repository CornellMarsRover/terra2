import {Vector3} from 'three';
import {fk} from './arm.js';
import geometry from '../0596 arm/arm_0596_description/meshes/arm_0610_contact/geometry.json' with {type:'json'};
import hull from './end-effector-floor-hulls.json' with {type:'json'};

export const PRACTICE_FLOOR_Z=-.45;
// Old wrist roll + π, wrapped. Refit the approach heights so the CAD jaws
// can still reach each rock above the ground after the half turn.
export const PRACTICE_READY=[
  [-.292792022,1.415372760,.241979458,1.737289078,.105020461,2.401332654],
  [.025638247,1.451833586,.102103569,.087908156,-.046431577,-1.853519654],
  [.370375246,1.389991274,.556967852,2.010038642,.635849010,-.748467654],
];
const margin=.00025; // CAD hull file rounds to micrometres.
const hinge=new Vector3(...geometry.head_pivot_wrist_m);
const headAxis=new Vector3(...geometry.head_axis_wrist).normalize();
const jawAxis=new Vector3(...geometry.axes_flange.map(row=>row[1])).normalize();
const up=new Vector3(0,0,1);
const minAlong=(vertices,a)=>{
  let lowest=Infinity;
  for(const [x,y,z] of vertices)lowest=Math.min(lowest,x*a.x+y*a.y+z*a.z);
  return lowest;
};

// Same rigid transformations as the rendered flange, tilted head, and sliding jaws.
export function lowestEndEffector(chain,motion,jawSlides=null) {
  const {point,orientation}=fk(chain,motion.slice(0,6));
  const wristUp=up.clone().applyQuaternion(orientation.invert());
  const headUp=wristUp.clone().applyAxisAngle(headAxis,-motion[6]);
  const pivotCorrection=hinge.dot(wristUp)-hinge.dot(headUp);
  const inward=.04*(1-motion[7]);
  const [left,right]=jawSlides?jawSlides(motion[7]):[inward,inward];
  const slide=headUp.dot(jawAxis);
  return point.z+Math.min(minAlong(hull.base,wristUp),pivotCorrection+Math.min(
    minAlong(hull.head,headUp),minAlong(hull.left,headUp)+left*slide,minAlong(hull.right,headUp)-right*slide));
}

export function clipAtFloor(chain,from,to,jawSlides=null) {
  const delta=to.map((n,i)=>n-from[i]);
  const count=Math.max(1,Math.ceil(Math.max(...delta.map(Math.abs))/.05));
  const at=t=>from.map((x,i)=>x+delta[i]*t);
  const clearance=v=>lowestEndEffector(chain,v,jawSlides)-(PRACTICE_FLOOR_Z+margin);
  const legal=v=>clearance(v)>=0;
  for(let i=1;i<=count;i++){
    const next=at(i/count);
    const gap=clearance(next);
    if(gap>=0)continue;
    // Estimate the speed of the lowest CAD surface at first contact.
    const downwardM=Math.max(0,(clearance(at((i-1)/count))-gap)*count);
    let lo=(i-1)/count,hi=i/count;
    for(let j=0;j<11;j++){
      const mid=(lo+hi)/2;
      if(legal(at(mid)))lo=mid;else hi=mid;
    }
    return {motion:at(lo),blocked:true,downwardM};
  }
  return {motion:to,blocked:false};
}
