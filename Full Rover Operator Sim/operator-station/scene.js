import * as T from 'three';
import mdrs from '../gazebo/terrain/mdrs/practice.json';
import mdrsPhoto from '../gazebo/terrain/mdrs/ortho.jpg?url';
import {mdrsGroundMaterial} from './desert-detail.js';
import {createRockPractice} from './rock-practice.js';
import {createPracticeTof} from './practice-tof.js';
import endEffectorHulls from './end-effector-floor-hulls.json';
import {PRACTICE_FLOOR_Z} from './ee-floor.js';
import {addPracticeRover,PRACTICE_ARM_BASE_X} from './arm-practice-stage.js';
import armCameraProfile from '../0596 arm/arm_0596_description/urdf/arm_camera.json';
import cameraProfile from '../0596 arm/arm_0596_description/urdf/gripper_cameras.json';
import {STLLoader} from 'three/addons/loaders/STLLoader.js';
import urdf from '../0596 arm/arm_0596_description/urdf/arm_0596.urdf?raw';
import {OBJLoader} from 'three/addons/loaders/OBJLoader.js';
import mastLite from './mast-lite.obj?url';
import {moduleNames, roverGeometry} from './controls.js';
import {makeSuspension} from './suspension-visual.js';
import gripperGeometry from '../0596 arm/arm_0596_description/meshes/arm_0610_contact/geometry.json';
import gripperBase from '../0596 arm/arm_0596_description/meshes/arm_0610_contact/arm_0610_base.stl?url';
import gripperHead from '../0596 arm/arm_0596_description/meshes/arm_0610_contact/arm_0610_head.stl?url';
import gripperLeft from '../0596 arm/arm_0596_description/meshes/arm_0610_contact/arm_0610_left.stl?url';
import gripperRight from '../0596 arm/arm_0596_description/meshes/arm_0610_contact/arm_0610_right.stl?url';

const meshFiles = import.meta.glob('../drives/rover_base_description/meshes/*.obj',
  {eager: true, query: '?url', import: 'default'});

function makeBase(rover) {
  const links = {sim_chassis: rover};
  const wheels = moduleNames.map(name => {
    const corner = roverGeometry.corners[name];
    const steer = new T.Group(), roll = new T.Group();
    steer.name = name + '_steer';
    roll.name = name + '_wheel';
    steer.position.set(...corner.steer_xyz);
    roll.position.set(...corner.hub_from_steer);
    const interfaceMaterial = new T.MeshStandardMaterial({color:0x808c96, roughness:.7});
    for (const part of corner.sim_interface ?? []) {
      const geometry = part.kind === 'box' ? new T.BoxGeometry(...part.size) :
        new T.CylinderGeometry(part.radius, part.radius, part.length, 24).rotateX(Math.PI / 2);
      const visual = new T.Mesh(geometry, interfaceMaterial);
      visual.position.set(...part.xyz);
      steer.add(visual);
    }
    rover.add(steer);
    steer.add(roll);
    links[steer.name] = steer;
    links[roll.name] = roll;
    return {steer,roll,restZ:corner.steer_xyz[2]};
  });

  const mountSuspension=makeSuspension(rover,wheels,moduleNames,roverGeometry.corners);
  const loader = new OBJLoader();
  const loaded = new Map();
  const materials = new Map();
  const ready = Promise.all(Object.entries(roverGeometry.meshes).flatMap(([link, entries]) =>
    entries.map(async ({file, rgba, xyz = [0,0,0], rpy = [0,0,0]}) => {
      const url=file==='meshes/mast_and_deck_equipment.obj'
        ?mastLite:meshFiles['../drives/rover_base_description/' + file];
      if (!loaded.has(file)) loaded.set(file, loader.loadAsync(url));
      const group = (await loaded.get(file)).clone(true);
      if (!materials.has(rgba)) {
        const rgb = rgba.split(/\s+/).slice(0, 3).map(Number);
        materials.set(rgba, new T.MeshStandardMaterial({color: new T.Color(...rgb), roughness: 0.78}));
      }
      const material = materials.get(rgba);
      if(file === 'meshes/suspension.obj') { mountSuspension(group,material); return; }
      group.traverse(child => { if (child.isMesh) child.material = material; });
      group.position.set(...xyz);
      group.rotation.set(...rpy, 'ZYX');
      links[link].add(group);
    })
  ));
  return {wheels, ready};
}


const files=import.meta.glob('../0596 arm/arm_0596_description/meshes/*.stl',{eager:true,query:'?url',import:'default'});
const fullArmUrls=new Map(Object.entries(files).map(([path,url])=>[path.split('/').pop(),url]));
const V=(x,y,z)=>new T.Vector3(x,y,z);
const xyz=(node,attr,defaultValue='0 0 0')=>(node?.getAttribute(attr)??defaultValue).trim().split(/\s+/).map(Number);
const rot=(angles)=>new T.Quaternion().setFromEuler(new T.Euler(...angles,'ZYX'));
const core=new T.MeshStandardMaterial({color:0xb4bbc1,metalness:.18,roughness:.62});
const brass=new T.MeshStandardMaterial({color:0xf0ad61,metalness:.25,roughness:.54});
function mesh(geometry,color){return new T.Mesh(geometry,new T.MeshStandardMaterial({color,roughness:.76}));}

function makeArm(root,detailed){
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
  const tip=links.get('wrist_flange'),fixedGripper=new T.Group();
  tip.add(fixedGripper);
  const arm={chain,pivots,tip,fixedGripper,links};
  if(!detailed){
    makeProxyArm(root,arm);
    return {...arm,ready:Promise.resolve()};
  }
  const pending=[],loader=new STLLoader(),loaded=new Map();
  for(const link of xml.querySelectorAll('link')){
    const group=links.get(link.getAttribute('name'));
    if(!group)continue;
    for(const visual of link.querySelectorAll('visual')){
      const model=visual.querySelector('mesh'); if(!model)continue;
      const name=model.getAttribute('filename').split('/').pop();
      const file=fullArmUrls.get(name);
      if(!file){pending.push(Promise.reject(Error('Missing STL '+name)));continue;}
      if(!loaded.has(file))loaded.set(file,loader.loadAsync(file));
      pending.push(loaded.get(file).then(g=>{
        const color=visual.querySelector('material > color');
        const material=color
          ? new T.MeshStandardMaterial({color:new T.Color().setRGB(...xyz(color,'rgba').slice(0,3)),roughness:.62})
          : link.getAttribute('name')==='wrist_flange'?brass:core;
        const m=new T.Mesh(g,material);
        const o=visual.querySelector('origin');
        m.position.set(...xyz(o,'xyz')); m.quaternion.copy(rot(xyz(o,'rpy')));
        m.scale.set(...xyz(model,'scale','1 1 1'));
        (name==='arm_0610_gripper.stl'?fixedGripper:group).add(m);
      }));
    }
  }
  return {...arm,ready:Promise.all(pending)};
}

function makeProxyArm(root,arm){
  // The six URDF pivots still follow the real joint state. Drive needs only
  // the envelope and pose, so it fetches no STL files for the arm.
  const links=[root,...arm.pivots];
  const linkRadius=[.069,.058,.037,.049,.034,.027];
  const up=V(0,1,0);
  const hub=new T.SphereGeometry(1,8,5);
  arm.chain.forEach(({offset},i)=>{
    const radius=linkRadius[i];
    const joint=new T.Mesh(hub,i===0?brass:core);
    joint.scale.setScalar(radius);
    links[i].add(joint);
    const length=offset.length();
    if(length<.001)return;
    const tube=new T.Mesh(new T.CylinderGeometry(radius*.68,radius*.82,length,8,1),core);
    tube.position.copy(offset).multiplyScalar(.5);
    tube.quaternion.setFromUnitVectors(up,offset.clone().normalize());
    links[i].add(tube);
  });
  const wrist=new T.Mesh(new T.BoxGeometry(.12,.072,.075),brass);
  wrist.position.x=.054;
  arm.tip.add(wrist);
}

function makeFingers(tip){
  return [-1,1].map(side=>{
    const finger=mesh(new T.BoxGeometry(.085,.014,.022),0xd8a978);
    tip.add(finger);
    return [side,finger];
  });
}

function poseArm(arm,state){
  arm.pivots.forEach((pivot,i)=>pivot.quaternion.setFromAxisAngle(arm.chain[i].axis,state.q[i]));
}

function poseFingers(fingers,grip){
  fingers.forEach(([side,finger])=>finger.position.set(.065,side*(.016+.044*grip),0));
}

function makeContactGripper(tip){
  const shell=new T.Group(),head=new T.Group(),neutral=new T.Group();
  const jaws=[new T.Group(),new T.Group()];
  const hinge=V(...gripperGeometry.head_pivot_wrist_m);
  const axis=V(...gripperGeometry.head_axis_wrist).normalize();
  const slide=V(...gripperGeometry.axes_flange.map(row=>row[1])).normalize();
  const material=new T.MeshStandardMaterial({color:new T.Color(.12,.27,.69),roughness:.62});
  head.position.copy(hinge);
  // Gazebo's meshes share wrist-zero coordinates, not hinge-local coordinates.
  neutral.position.copy(hinge).negate();
  neutral.add(...jaws);head.add(neutral);shell.add(head);tip.add(shell);
  shell.visible=false;
  let requested=false,loaded=false;
  return state=>{
    const travel=state.jaw_slide_m;
    const available=Number.isFinite(state.head_rad)&&Array.isArray(travel)&&
      travel.length===2&&travel.every(Number.isFinite);
    if(available&&!requested){
      requested=true;
      const loader=new STLLoader();
      const assets=[[shell,gripperBase],[neutral,gripperHead],[jaws[0],gripperLeft],[jaws[1],gripperRight]];
      Promise.all(assets.map(([,file])=>loader.loadAsync(file))).then(geometry=>{
        assets.forEach(([group],i)=>group.add(new T.Mesh(geometry[i],material)));
        loaded=true;
      }).catch(err=>console.warn('Articulated gripper mesh load failed',err));
    }
    shell.visible=available&&loaded;
    if(!shell.visible)return false;
    head.quaternion.setFromAxisAngle(axis,state.head_rad);
    jaws.forEach((jaw,i)=>jaw.position.copy(slide).multiplyScalar(i===0?travel[i]:-travel[i]));
    return true;
  };
}
function makeMdrs(){
  const group=new T.Group();
  const surface=new T.BufferGeometry();
  const vertices=mdrs.vertices_cm.flatMap(([x,y,z])=>[x*.01,y*.01,z*.01]);
  const [e0,n0,e1,n1]=mdrs.texture_bounds_m;
  const uv=mdrs.vertices_cm.flatMap(([x,y])=>[(x*.01-e0)/(e1-e0),(y*.01-n0)/(n1-n0)]);
  surface.setAttribute('position',new T.Float32BufferAttribute(vertices,3));
  surface.setAttribute('uv',new T.Float32BufferAttribute(uv,2));
  surface.setIndex(mdrs.triangles.flat());
  surface.computeVertexNormals();
  const texture=new T.TextureLoader().load(mdrsPhoto);
  texture.colorSpace=T.SRGBColorSpace;
  group.add(new T.Mesh(surface,mdrsGroundMaterial(texture)));
  const rock=new T.BufferGeometry();
  rock.setAttribute('position',new T.Float32BufferAttribute(mdrs.rock_vertices.flat(),3));
  rock.setIndex(mdrs.rock_triangles.flat());
  const flatRock=rock.toNonIndexed();
  flatRock.computeVertexNormals();
  const palette=[0xa38a70,0xb29a7e,0x8b7566].map(color=>new T.MeshStandardMaterial({color,roughness:1}));
  mdrs.rocks.forEach(({xyz,scale,yaw_deg},i)=>{
    const instance=new T.Mesh(flatRock,palette[i%palette.length]);
    instance.position.set(...xyz);
    instance.scale.set(...scale);
    instance.rotation.z=yaw_deg*Math.PI/180;
    group.add(instance);
  });
  return group;
}

export function buildScene({lite=false}={}){
  const renderer=new T.WebGLRenderer({antialias:!lite, powerPreference:'high-performance'});
  renderer.setPixelRatio(1);
  const scene=new T.Scene();scene.background=new T.Color(0x202a30);
  scene.fog=new T.FogExp2(0x202a30,.036);
  const sun=new T.DirectionalLight(0xfff0da,2.6);sun.position.set(4,-4,7);
  scene.add(new T.HemisphereLight(0xbcdfff,0x716050,2),sun);
  const floor=mesh(new T.PlaneGeometry(100,100),0x4b443b);floor.position.z=-.018;scene.add(floor);
  const grid=new T.GridHelper(30,60,0x9b8970,0x645b50);grid.rotation.x=Math.PI/2;scene.add(grid);
  const desert=makeMdrs();scene.add(desert);
  let terrainKey=null;
  function showTerrain(key){
    const useDesert=key==='mdrs-practice';
    if(terrainKey===useDesert)return;
    terrainKey=useDesert;
    desert.visible=useDesert;floor.visible=!useDesert;grid.visible=!useDesert;
    const sky=useDesert?0xb1c4d2:0x202a30;
    scene.background.setHex(sky);
    scene.fog.color.setHex(sky);scene.fog.density=useDesert?.019:.036;
  }

  const rover=new T.Group();scene.add(rover);
  const base = makeBase(rover);
  const armRoot = new T.Group();
  armRoot.position.set(...roverGeometry.arm_mount);
  armRoot.rotation.z = roverGeometry.arm_mount_yaw;
  rover.add(armRoot);
  const arm=makeArm(armRoot,false);
  const fingers=makeFingers(arm.tip);
  const armOnlyScene=new T.Scene();
  armOnlyScene.background=new T.Color(0x202a30);
  armOnlyScene.add(sun.clone(),new T.HemisphereLight(0xbcdfff,0x716050,2));
  const practiceGround=PRACTICE_FLOOR_Z;
  const practice=createRockPractice({groundZ:practiceGround});
  const practiceStage=new T.Group();
  addPracticeRover(practiceStage,practiceGround);
  armOnlyScene.add(practiceStage);
  const rockGeo=new T.DodecahedronGeometry(1);
  rockGeo.computeBoundingBox();
  const extent=rockGeo.boundingBox.max;
  const practiceMeshes=practice.rocks.map(({radius},i)=>{
    const m=mesh(rockGeo,[0x8e745a,0xa2907a,0x5d6565][i]);
    m.scale.set(radius/extent.x,radius*(1-.07*i)/extent.y,radius/extent.z);
    m.rotation.z=.43+i*.67;
    practiceStage.add(m);
    return m;
  });
  const rockVertex=rockGeo.getAttribute('position');
  const supportVertices=practiceMeshes.map(m=>Array.from({length:rockVertex.count},(_,i)=>
    new T.Vector3().fromBufferAttribute(rockVertex,i).multiply(m.scale)));
  const supportDirection=new T.Vector3(), supportOrientation=new T.Quaternion();
  function rockSupport(rock,axis){
    const i=practice.rocks.indexOf(rock);
    const orientation=rock.quaternion?supportOrientation.fromArray(rock.quaternion):supportOrientation.copy(practiceMeshes[i].quaternion);
    supportDirection.fromArray(axis).applyQuaternion(orientation.invert());
    let lo=0,hi=0;
    for(const vertex of supportVertices[i]){
      const distance=vertex.dot(supportDirection);
      lo=Math.min(lo,distance);hi=Math.max(hi,distance);
    }
    return [-lo,hi];
  }
  function practiceJawSlides(grip){
    const halfGap=.00394+.04*grip;
    const stops=practice.jawStops?.();
    return [0,1].map(i=>T.MathUtils.clamp(.04394-Math.max(halfGap,stops?.[i]??0),0,.04));
  }
  const practiceFeeds=new Map();
  const headHinge=V(...gripperGeometry.head_pivot_wrist_m);
  const headAxis=V(...gripperGeometry.head_axis_wrist).normalize();
  const jawAxis=V(...gripperGeometry.axes_flange.map(row=>row[1])).normalize();
  const approachAxis=V(...gripperGeometry.axes_flange.map(row=>row[0])).normalize();
  const padCenter=V(...gripperGeometry.origin_m).addScaledVector(approachAxis,.07104);
  const practicePadFaces=[gripperGeometry.left,gripperGeometry.right].map(part=>{
    const [[front,bottom],[back,top]]=part.pad_face_bounds_xz_m;
    return {min:[front-.07104,-top],max:[back-.07104,-bottom],thickness:.008};
  });
  const gripperOrigin=V(...gripperGeometry.origin_m);
  const lensSetback=.040; // Estimate: 4 mm ahead of the shell's foremost CAD extent.
  const lensPoint=gripperOrigin.clone().addScaledVector(approachAxis,lensSetback);
  const tipRange=Math.max(...[...endEffectorHulls.left,...endEffectorHulls.right].map(p=>
    V(...p).sub(lensPoint).dot(approachAxis)));
  const scanTof=createPracticeTof(tipRange);
  const tofTargets=practiceStage.children.filter(object=>object.isMesh);
  const tofWorldPoint=V(),tofWorldRotation=new T.Quaternion();
  let tofColor='red';
  const optical=new T.Quaternion().setFromRotationMatrix(
    new T.Matrix4().makeBasis(V(0,-1,0),V(0,0,1),V(-1,0,0)));
  let detail=null;
  function loadArm(){
    if(!detail){
      // The wrist has the same neutral geometry and base axes as the URDF.
      // Do not attach it to the rover or load its mesh until Arm is selected.
      const root=new T.Group();
      armOnlyScene.add(root);
      const model=makeArm(root,true);
      const cameraHinge=new T.Group(), mounts=new T.Group();
      cameraHinge.position.copy(headHinge);
      mounts.position.copy(headHinge).negate();
      cameraHinge.add(mounts);model.tip.add(cameraHinge);
      for(const [key,mount] of Object.entries(cameraProfile.mounts)){
        const camera=new T.PerspectiveCamera(cameraProfile.vertical_fov_deg,16/9,cameraProfile.near_m,12);
        camera.position.set(...mount.xyz_m);
        camera.quaternion.copy(rot(mount.rpy_deg.map(a=>a*Math.PI/180))).multiply(optical);
        // Camera 2's sensor is clocked opposite Camera 1 on the twin mount.
        // Correct only the operator image roll, preserving the optical ray and CAD mount.
        if(key==='2')camera.rotateZ(Math.PI);
        mounts.add(camera);practiceFeeds.set('Wrist '+key,camera);
      }
      const upperCam=new T.PerspectiveCamera(armCameraProfile.vertical_fov_deg,4/3,.006,12);
      upperCam.position.set(...armCameraProfile.xyz_m);
      upperCam.quaternion.copy(rot(armCameraProfile.rpy_deg.map(a=>a*Math.PI/180))).multiply(optical);
      model.links.get(armCameraProfile.parent_link).add(upperCam);
      practiceFeeds.set('Arm camera',upperCam);
      practiceFeeds.set('Rover front',camera(practiceStage,'Rover front',[-.14,-.235,.31],[.58+PRACTICE_ARM_BASE_X,-.015,-.40],65)[1]);
      const lens=mesh(new T.CircleGeometry(.003,12),0x20282d);
      lens.position.copy(lensPoint);
      lens.quaternion.setFromUnitVectors(V(0,0,1),approachAxis);
      mounts.add(lens);
      detail={model,root,cameraHinge,lens,drawGripper:makeContactGripper(model.tip)};
    }
    return detail.model.ready;
  }
  function camera(parent,name,position,target,fov){
    const cam=new T.PerspectiveCamera(fov,1,.035,65);cam.up.set(0,0,1);
    cam.position.set(...position);cam.lookAt(...target);parent.add(cam);return [name,cam];
  }
  const feeds=new Map([
    camera(rover,'Front',[-.49,0,.69],[-2.30,0,.23],78),
    camera(rover,'Rear',[.49,0,.67],[2,0,.19],76),
    camera(arm.tip,'Wrist',[.1,0,.06],[1.3,0,0],66),
    camera(rover,'Mast',[.26,-.145,1.80],[-3,-.145,.35],82),
    camera(rover,'Left',[-.1,-.49,.66],[-.3,-2,.05],78),
    camera(rover,'Right',[-.1,.49,.66],[-.3,2,.05],78),
  ]);
  const chase=new T.PerspectiveCamera(42,1,.045,75);chase.up.set(0,0,1);
  const armCamera=new T.PerspectiveCamera(38,1,.015,10);
  armCamera.up.set(0,0,1);
  const armCenter=V(.17,0,.44);
  const armOrbit={angle:-1.25,tilt:.29,distance:1.62};
  const practiceOrbit={angle:-1.08,tilt:.56,distance:1.95};
  const practiceCenter=V(.23,-.015,-.21);
  let practiceView=false;
  const driveOrbit={angle:.68,tilt:.36,distance:3.3};
  function orbitView(view){return view==='arm'?(practiceView?practiceOrbit:armOrbit):driveOrbit;}
  const contexts=new WeakMap();
  const feedCameras=[...feeds.values()];
  function renderCanvas(canvas,camera,size,world=scene){
    const cap=lite?([chase,armCamera].includes(camera)?[960,540]:[320,240]):[1400,850];
    const cw=canvas.clientWidth,ch=canvas.clientHeight;
    const scale=Math.min(1,cap[0]/Math.max(1,cw),cap[1]/Math.max(1,ch));
    const width=size?.[0]??Math.max(1,Math.round(cw*scale));
    const height=size?.[1]??Math.max(1,Math.round(ch*scale));
    if(width<5||height<5)return;
    if(renderer.domElement.width!==width||renderer.domElement.height!==height) renderer.setSize(width,height,false);
    if(camera.aspect!==width/height){camera.aspect=width/height;camera.updateProjectionMatrix();}
    renderer.render(world,camera);
    if(canvas.width!==width)canvas.width=width;
    if(canvas.height!==height)canvas.height=height;
    if(!contexts.has(canvas))contexts.set(canvas,canvas.getContext('2d',{alpha:false}));
    contexts.get(canvas).drawImage(renderer.domElement,0,0);
  }
  function poseRover(state){
    showTerrain(state.terrain);
    const z=Number.isFinite(state.z)?state.z:0;
    rover.position.set(state.x,state.y,z);
    rover.rotation.set(state.body_roll??0,state.body_pitch??0,state.heading,'ZYX');
    const samples=state.suspension?.travel_m;
    const travel=Array.isArray(samples)&&samples.length===base.wheels.length&&samples.every(Number.isFinite)
      ?samples:null;
    base.wheels.forEach(({steer,roll,restZ,poseSuspension},i)=>{
      // Gazebo supplies an upward displacement from each CAD ride-height seat.
      const bump=travel?.[i]??0;
      steer.position.z=restZ+bump;
      poseSuspension(bump);
      steer.rotation.z=state.wheels[i].angle;
      roll.rotation.y=state.wheels[i].roll??0;
    });
    poseArm(arm,state);
    poseFingers(fingers,state.grip);
    return z;
  }
  function drawArm(state,twin,cams,dt){
    if(!detail||!twin?.clientWidth)return;
    poseArm(detail.model,state);
    const isPractice=practiceView=state.practice===true;
    practiceStage.visible=detail.lens.visible=isPractice;
    detail.root.position.x=isPractice?PRACTICE_ARM_BASE_X:0;
    if(isPractice){
      const q=detail.cameraHinge.quaternion.setFromAxisAngle(headAxis,state.head_rad);
      const tip=detail.model.tip, transform=tip.getWorldQuaternion(new T.Quaternion());
      const center=tip.localToWorld(padCenter.clone().sub(headHinge).applyQuaternion(q).add(headHinge));
      center.x-=PRACTICE_ARM_BASE_X; // The rock exercise keeps its arm-relative coordinates.
      const opening=Math.max(0,.08788-state.jaw_slide_m[0]-state.jaw_slide_m[1]);
      practice.step({center:center.toArray(),axis:jawAxis.clone().applyQuaternion(q).applyQuaternion(transform).toArray(),
        approach:approachAxis.clone().applyQuaternion(q).applyQuaternion(transform).toArray(),
        openingM:opening,support:rockSupport,padFaces:practicePadFaces,headRad:state.head_rad,dt});
      const grip=T.MathUtils.clamp((opening-.00788)/.08,0,1);
      detail.model.fixedGripper.visible=!detail.drawGripper({...state,jaw_slide_m:practiceJawSlides(grip)});
      practice.rocks.forEach(({position:[x,y,z],quaternion},i)=>{
        practiceMeshes[i].position.set(x+PRACTICE_ARM_BASE_X,y,z);
        if(quaternion)practiceMeshes[i].quaternion.fromArray(quaternion);
      });
      practiceStage.updateMatrixWorld(true);
      tofColor=scanTof(detail.lens.getWorldPosition(tofWorldPoint),
        detail.lens.getWorldQuaternion(tofWorldRotation),tofTargets);
    }else detail.model.fixedGripper.visible=!detail.drawGripper(state);
    // Widen the framing on narrow displays without moving the arm's base frame.
    const o=isPractice?practiceOrbit:armOrbit, target=isPractice?practiceCenter:armCenter;
    const distance=o.distance*Math.max(1,twin.clientHeight/twin.clientWidth);
    const horizontal=distance*Math.cos(o.tilt);
    armCamera.position.set(target.x+horizontal*Math.cos(o.angle),
      target.y+horizontal*Math.sin(o.angle),target.z+distance*Math.sin(o.tilt));
    armCamera.lookAt(target);
    renderCanvas(twin,armCamera,undefined,armOnlyScene);
    if(isPractice)for(const [name,canvas] of cams){
      const feed=practiceFeeds.get(name);
      if(feed&&canvas.clientWidth)renderCanvas(canvas,feed,name==='Arm camera'?[320,240]:[320,180],armOnlyScene);
    }
  }
  return {
    chain:arm.chain,ready:base.ready,feeds,loadArm,
    practiceFeedNames:['Arm camera','Wrist 1','Wrist 2','Rover front'],
    practiceTcp:angle=>padCenter.clone().sub(headHinge).applyAxisAngle(headAxis,angle).add(headHinge),
    resetRocks:()=>practice.reset(),
    heldRock:()=>practice.rocks.findIndex(rock=>rock.held),
    practiceJawSlides,practiceGraspOpening:practice.graspOpeningM,tofColor:()=>tofColor,
    capture(canvas,index){renderCanvas(canvas,feedCameras[index],[640,480]);},
    orbit(dx,dy,view){
      const o=orbitView(view);
      o.angle-=dx*.008;
      o.tilt=T.MathUtils.clamp(o.tilt+dy*.006,0,Math.PI/2-.0001);
    },
    zoom(delta,view){
      const o=orbitView(view);
      o.distance=T.MathUtils.clamp(o.distance*Math.exp(delta*.001),
        view==='arm'?.45:1.1,view==='arm'?3.6:8);
    },
    draw(state,twin,cams,view,streamFeeds,dt=0){
      if(view==='arm'){
        if(streamFeeds)poseRover(state);
        drawArm(state,twin,cams,dt);
        return;
      }
      const z=poseRover(state);
      if(twin?.clientWidth){
        const a=state.heading+driveOrbit.angle;
        const horizontal=driveOrbit.distance*Math.cos(driveOrbit.tilt);
        chase.position.set(state.x+horizontal*Math.cos(a),state.y+horizontal*Math.sin(a),
          z+.62+driveOrbit.distance*Math.sin(driveOrbit.tilt));
        chase.lookAt(state.x,state.y,z+.62);
        renderCanvas(twin,chase);
      }
      cams.forEach((canvas,name)=>{if(canvas.clientWidth)renderCanvas(canvas,feeds.get(name));});
    }
  };
}
