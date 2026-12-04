import * as T from 'three';
import {STLLoader} from 'three/addons/loaders/STLLoader.js';
import urdf from '../0596 arm/arm_0596_description/urdf/arm_0596.urdf?raw';
import {wheelPositions} from './controls.js';

const files=import.meta.glob('./meshes-preview/*.stl',{eager:true,query:'?url',import:'default'});
const V=(x,y,z)=>new T.Vector3(x,y,z);
const xyz=(node,attr,defaultValue='0 0 0')=>(node?.getAttribute(attr)??defaultValue).trim().split(/\s+/).map(Number);
const rot=(angles)=>new T.Quaternion().setFromEuler(new T.Euler(...angles,'ZYX'));
const core=new T.MeshStandardMaterial({color:0xb4bbc1,metalness:.18,roughness:.62});
const brass=new T.MeshStandardMaterial({color:0xf0ad61,metalness:.25,roughness:.54});
function mesh(geometry,color){return new T.Mesh(geometry,new T.MeshStandardMaterial({color,roughness:.76}));}

function makeArm(root){
  const xml=new DOMParser().parseFromString(urdf,'text/xml');
  const chain=[],pivots=[],links=new Map([['base_link',root]]);
  let parent='base_link';
  while(parent!=='wrist_flange'){
    const joint=[...xml.querySelectorAll('joint')].find(j=>j.querySelector('parent').getAttribute('link')===parent);
    if(!joint) throw Error('0596 arm chain is incomplete');
    const origin=joint.querySelector('origin');
    const knee=new T.Group(), offset=V(...xyz(origin,'xyz')), frame=rot(xyz(origin,'rpy'));
    knee.position.copy(offset);knee.quaternion.copy(frame);links.get(parent).add(knee);
    const axis=V(...xyz(joint.querySelector('axis'),'xyz')).normalize();
    const pivot=new T.Group();knee.add(pivot);pivots.push(pivot);
    parent=joint.querySelector('child').getAttribute('link');links.set(parent,pivot);
    chain.push({offset,frame,axis,name:joint.getAttribute('name')});
  }
  const pending=[],loader=new STLLoader();
  for(const link of xml.querySelectorAll('link')){
    const group=links.get(link.getAttribute('name'));
    if(!group)continue;
    for(const visual of link.querySelectorAll('visual')){
      const model=visual.querySelector('mesh'); if(!model)continue;
      const name=model.getAttribute('filename').split('/').pop();
      const file=Object.entries(files).find(([key])=>key.endsWith('/'+name))?.[1];
      if(!file){pending.push(Promise.reject(Error('Missing STL '+name)));continue;}
      pending.push(loader.loadAsync(file).then(g=>{
        const m=new T.Mesh(g,link.getAttribute('name')==='wrist_flange'?brass:core);
        const o=visual.querySelector('origin');
        m.position.set(...xyz(o,'xyz')); m.quaternion.copy(rot(xyz(o,'rpy')));
        m.scale.set(...xyz(model,'scale','1 1 1'));group.add(m);
      }));
    }
  }
  return {chain,pivots,tip:links.get('wrist_flange'),ready:Promise.all(pending)};
}
export function buildScene(){
  const renderer=new T.WebGLRenderer({antialias:true, powerPreference:'high-performance'});
  renderer.setPixelRatio(1);
  const scene=new T.Scene();scene.background=new T.Color(0x202a30);
  scene.fog=new T.FogExp2(0x202a30,.036);
  const sun=new T.DirectionalLight(0xfff0da,2.6);sun.position.set(4,-4,7);
  scene.add(new T.HemisphereLight(0xbcdfff,0x716050,2),sun);
  const floor=mesh(new T.PlaneGeometry(100,100),0x4b443b);floor.position.z=-.018;scene.add(floor);
  const grid=new T.GridHelper(30,60,0x9b8970,0x645b50);grid.rotation.x=Math.PI/2;scene.add(grid);
  for(const [x,y,h] of [[3,-1,.21],[2,1.25,.34],[4,1.5,.49],[-2,2,.27],[-1.8,-2,.45]]){
    const block=mesh(new T.BoxGeometry(.76,.60,h),0x8c6953);block.position.set(x,y,h/2);scene.add(block);
    const edges=new T.LineSegments(new T.EdgesGeometry(block.geometry),new T.LineBasicMaterial({color:0xb89571}));block.add(edges);
  }

  const rover=new T.Group();scene.add(rover);
  const deck=mesh(new T.BoxGeometry(.84,.53,.155),0x576971);deck.position.z=.255;rover.add(deck);
  const plate=mesh(new T.BoxGeometry(.7,.48,.045),0x9a6b43);plate.position.z=.353;rover.add(plate);
  const wheels=wheelPositions.map(([x,y])=>{
    const group=new T.Group();group.position.set(x,y,.145);rover.add(group);
    const tire=mesh(new T.CylinderGeometry(.145,.145,.095,28),0x181d20);group.add(tire);
    const hub=mesh(new T.CylinderGeometry(.075,.075,.104,18),0x81919b);group.add(hub);
    return group;
  });
  const armRoot=new T.Group();armRoot.position.set(.11,0,.38);rover.add(armRoot);
  const arm=makeArm(armRoot);
  const fingers=[-1,1].map(i=>{
    const m=mesh(new T.BoxGeometry(.085,.014,.022),0xd8a978);arm.tip.add(m);return [i,m];
  });
  function camera(parent,name,position,target,fov){
    const cam=new T.PerspectiveCamera(fov,1,.035,65);cam.up.set(0,0,1);
    cam.position.set(...position);cam.lookAt(...target);parent.add(cam);return [name,cam];
  }
  const feeds=new Map([
    camera(rover,'Front', [.45,0,.46],[2.3,0,.23],78),
    camera(rover,'Rear',[-.46,0,.42],[-2,0,.19],76),
    camera(arm.tip,'Wrist',[.1,0,.06],[1.3,0,0],66),
    camera(rover,'Mast',[-.24,0,.64],[2.6,0,.15],82),
    camera(rover,'Left',[-.1,.28,.45],[.3,2,.05],78),
    camera(rover,'Right',[-.1,-.28,.45],[.3,-2,.05],78),
  ]);
  const chase=new T.PerspectiveCamera(42,1,.045,75);chase.up.set(0,0,1);
  let viewAngle=-.88,viewTilt=.55,viewDistance=2.75;
  function renderCanvas(canvas,camera,size){
    const width=size?.[0]??Math.max(1,Math.min(1400,Math.round(canvas.clientWidth)));
    const height=size?.[1]??Math.max(1,Math.min(850,Math.round(canvas.clientHeight)));
    if(width<5||height<5)return;
    if(renderer.domElement.width!==width||renderer.domElement.height!==height) renderer.setSize(width,height,false);
    camera.aspect=width/height; camera.updateProjectionMatrix();
    renderer.render(scene,camera);
    if(canvas.width!==width)canvas.width=width;
    if(canvas.height!==height)canvas.height=height;
    canvas.getContext('2d',{alpha:false}).drawImage(renderer.domElement,0,0);
  }
  return {
    chain:arm.chain,ready:arm.ready,feeds,
    capture(canvas,index){renderCanvas(canvas,[...feeds.values()][index],[640,480]);},
    orbit(dx,dy){viewAngle-=dx*.008;viewTilt=T.MathUtils.clamp(viewTilt+dy*.006,.17,1.3);},
    zoom(delta){viewDistance=T.MathUtils.clamp(viewDistance*Math.exp(delta*.001),1.1,8);},
    draw(state,twin,cams){
      rover.position.set(state.x,state.y,0);rover.rotation.z=state.heading;
      wheels.forEach((g,i)=>{g.rotation.z=state.wheels[i].angle;});
      arm.pivots.forEach((pivot,i)=>pivot.quaternion.setFromAxisAngle(arm.chain[i].axis,state.q[i]));
      fingers.forEach(([side,f])=>f.position.set(.065, side*(.016+.044*state.grip),0));
      if(twin?.clientWidth){
        const a=state.heading+viewAngle;
        chase.position.set(state.x+Math.cos(a)*viewDistance,state.y+Math.sin(a)*viewDistance,viewTilt*viewDistance);
        chase.lookAt(state.x,state.y,.46);renderCanvas(twin,chase);
      }
      cams.forEach((canvas,name)=>{if(canvas.clientWidth)renderCanvas(canvas,feeds.get(name));});
    }
  };
}
