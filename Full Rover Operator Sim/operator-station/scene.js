import * as T from 'three';
import mdrs from '../gazebo/terrain/mdrs/practice.json';
import mdrsPhoto from '../gazebo/terrain/mdrs/ortho.jpg?url';
import {STLLoader} from 'three/addons/loaders/STLLoader.js';
import urdf from '../0596 arm/arm_0596_description/urdf/arm_0596.urdf?raw';
import {OBJLoader} from 'three/addons/loaders/OBJLoader.js';
import {moduleNames, roverGeometry} from './controls.js';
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
    return {steer, roll};
  });

  const loader = new OBJLoader();
  const loaded = new Map();
  const materials = new Map();
  const ready = Promise.all(Object.entries(roverGeometry.meshes).flatMap(([link, entries]) =>
    entries.map(async ({file, rgba, xyz = [0,0,0], rpy = [0,0,0]}) => {
      if (!loaded.has(file)) loaded.set(file, loader.loadAsync(meshFiles['../drives/rover_base_description/' + file]));
      const group = (await loaded.get(file)).clone(true);
      if (!materials.has(rgba)) {
        const rgb = rgba.split(/\s+/).slice(0, 3).map(Number);
        materials.set(rgba, new T.MeshStandardMaterial({color: new T.Color(...rgb), roughness: 0.78}));
      }
      const material = materials.get(rgba);
      group.traverse(child => { if (child.isMesh) child.material = material; });
      group.position.set(...xyz);
      group.rotation.set(...rpy, 'ZYX');
      links[link].add(group);
    })
  ));
  return {wheels, ready};
}


const files=import.meta.glob('../0596 arm/arm_0596_description/meshes/*.stl',{eager:true,query:'?url',import:'default'});
const previews=import.meta.glob('./meshes-preview/*.stl',{eager:true,query:'?url',import:'default'});
const meshUrls=entries=>new Map(Object.entries(entries).map(([path,url])=>[path.split('/').pop(),url]));
const fullArmUrls=meshUrls(files), previewArmUrls=meshUrls(previews);
const V=(x,y,z)=>new T.Vector3(x,y,z);
const xyz=(node,attr,defaultValue='0 0 0')=>(node?.getAttribute(attr)??defaultValue).trim().split(/\s+/).map(Number);
const rot=(angles)=>new T.Quaternion().setFromEuler(new T.Euler(...angles,'ZYX'));
const core=new T.MeshStandardMaterial({color:0xb4bbc1,metalness:.18,roughness:.62});
const brass=new T.MeshStandardMaterial({color:0xf0ad61,metalness:.25,roughness:.54});
function mesh(geometry,color){return new T.Mesh(geometry,new T.MeshStandardMaterial({color,roughness:.76}));}

function makeArm(root,lite){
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
  const pending=[],loader=new STLLoader(),loaded=new Map();
  for(const link of xml.querySelectorAll('link')){
    const group=links.get(link.getAttribute('name'));
    if(!group)continue;
    for(const visual of link.querySelectorAll('visual')){
      const model=visual.querySelector('mesh'); if(!model)continue;
      const name=model.getAttribute('filename').split('/').pop();
      const file=(lite?previewArmUrls:fullArmUrls).get(name)??fullArmUrls.get(name);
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
  return {chain,pivots,tip,fixedGripper,ready:Promise.all(pending)};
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
  group.add(new T.Mesh(surface,new T.MeshStandardMaterial({map:texture,roughness:1})));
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
  const arm=makeArm(armRoot,lite);
  const drawGripper=makeContactGripper(arm.tip);
  const fingers=[-1,1].map(i=>{
    const m=mesh(new T.BoxGeometry(.085,.014,.022),0xd8a978);arm.tip.add(m);return [i,m];
  });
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
  let viewAngle=.68,viewTilt=.36,viewDistance=3.3;
  const contexts=new WeakMap();
  const feedCameras=[...feeds.values()];
  function renderCanvas(canvas,camera,size){
    const cap=lite?(camera===chase?[960,540]:[320,240]):[1400,850];
    const cw=canvas.clientWidth,ch=canvas.clientHeight;
    const scale=Math.min(1,cap[0]/Math.max(1,cw),cap[1]/Math.max(1,ch));
    const width=size?.[0]??Math.max(1,Math.round(cw*scale));
    const height=size?.[1]??Math.max(1,Math.round(ch*scale));
    if(width<5||height<5)return;
    if(renderer.domElement.width!==width||renderer.domElement.height!==height) renderer.setSize(width,height,false);
    if(camera.aspect!==width/height){camera.aspect=width/height;camera.updateProjectionMatrix();}
    renderer.render(scene,camera);
    if(canvas.width!==width)canvas.width=width;
    if(canvas.height!==height)canvas.height=height;
    if(!contexts.has(canvas))contexts.set(canvas,canvas.getContext('2d',{alpha:false}));
    contexts.get(canvas).drawImage(renderer.domElement,0,0);
  }
  return {
    chain:arm.chain,ready:Promise.all([base.ready,arm.ready]),feeds,
    capture(canvas,index){renderCanvas(canvas,feedCameras[index],[640,480]);},
    orbit(dx,dy){viewAngle-=dx*.008;viewTilt=T.MathUtils.clamp(viewTilt+dy*.006,0,Math.PI/2-.0001);},
    zoom(delta){viewDistance=T.MathUtils.clamp(viewDistance*Math.exp(delta*.001),1.1,8);},
    draw(state,twin,cams){
      showTerrain(state.terrain);
      const z=Number.isFinite(state.z)?state.z:0;
      rover.position.set(state.x,state.y,z);
      rover.rotation.set(state.body_roll??0,state.body_pitch??0,state.heading,'ZYX');
      base.wheels.forEach(({steer, roll}, i) => {
        steer.rotation.z = state.wheels[i].angle;
        roll.rotation.y = state.wheels[i].roll ?? 0;
      });
      arm.pivots.forEach((pivot,i)=>pivot.quaternion.setFromAxisAngle(arm.chain[i].axis,state.q[i]));
      const articulated=drawGripper(state);
      arm.fixedGripper.visible=!articulated;
      fingers.forEach(([side,f])=>{
        f.visible=!articulated;
        if(!articulated)f.position.set(.065, side*(.016+.044*state.grip),0);
      });
      if(twin?.clientWidth){
        const a=state.heading+viewAngle;
        const horizontal = viewDistance * Math.cos(viewTilt);
        chase.position.set(state.x + horizontal * Math.cos(a), state.y + horizontal * Math.sin(a),
          z+.62+viewDistance*Math.sin(viewTilt));
        chase.lookAt(state.x,state.y,z+.62);renderCanvas(twin,chase);
      }
      cams.forEach((canvas,name)=>{if(canvas.clientWidth)renderCanvas(canvas,feeds.get(name));});
    }
  };
}
