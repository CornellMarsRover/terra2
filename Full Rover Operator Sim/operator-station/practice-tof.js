import {Raycaster,Vector3} from 'three';

// Idealized half-angle until the physical sensor and mount are measured.
const beamSlope=Math.tan(8*Math.PI/180);
export const TOF_CAUTION_M=.075;

export function tofBand(distance,tip){
  if(!Number.isFinite(distance)||distance<0)return 'red';
  if(distance<.75*tip)return 'green';
  return distance<=tip+TOF_CAUTION_M?'yellow':'red';
}

export function createPracticeTof(tip){
  const ray=new Raycaster(), direction=new Vector3(), hits=[];
  ray.far=tip+TOF_CAUTION_M;
  const offsets=[[0,0],...Array.from({length:8},(_,i)=>{
    const angle=i*Math.PI/4;
    return [beamSlope*Math.cos(angle),beamSlope*Math.sin(angle)];
  })];
  return (origin,opticalRotation,targets)=>{
    let nearest=Infinity;
    for(const [x,y] of offsets){
      direction.set(x,y,1).normalize().applyQuaternion(opticalRotation);
      ray.set(origin,direction);
      hits.length=0;
      ray.intersectObjects(targets,false,hits);
      if(hits.length)nearest=Math.min(nearest,hits[0].distance);
    }
    return tofBand(nearest,tip);
  };
}
