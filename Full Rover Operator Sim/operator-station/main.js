import {Vector3} from 'three';
import {rosClient} from './ros_client.js';
import {suspensionSettings} from './suspension-settings.js';
import {mergeSuspension} from './suspension-telemetry.js';
import {contactRumble,supportsRumble,validContact} from './contact.js';
import {buildScene} from './scene.js';
import mdrs from '../gazebo/terrain/mdrs/practice.json';
import {ARM_FRONT,movePreview,previewGround} from './terrain_preview.js';
import {advanceRoll,clamp,createController,idle,limits,swerve} from './controls.js';
import {fk,jointBounds,stepIK} from './arm.js';

const $=s=>document.querySelector(s);
const $$=s=>[...document.querySelectorAll(s)];
const degrees=r=>r*180/Math.PI;
const rad=d=>d*Math.PI/180;
const controller=createController(),keys=new Set();
const state={x:0,y:0,heading:0,q:[0,-.35,.7,0,-.4,0],grip:.45,wheels:swerve(idle()).modules,limited:false};
const sceneStatus=$('#scene-status');
const params=new URLSearchParams(location.search);
const remote=params.get('ros')==='1';
const lite=params.get('quality')!=='full'&&params.get('lite')!=='0';
state.terrain=remote||params.get('terrain')==='flat'?'flat':'mdrs-practice';
let rosCameras=false;
const ros=remote ? rosClient(feedback=>{
  Object.assign(state,feedback,{contact:feedback.contact??null,head_rad:feedback.head_rad??null,jaw_slide_m:feedback.jaw_slide_m??null,suspension:mergeSuspension(state.suspension??null,feedback.suspension)});
  rosCameras=feedback.cameras===true;
}) : null;
const rumble=contactRumble();
const rumbleEnabled=$('#rumble-enabled');
rumbleEnabled.onchange=()=>{if(!rumbleEnabled.checked)rumble.stop();};
if(remote) $('#sim-label').textContent='GAZEBO PHYSICS';
else $('#sim-label').textContent='BROWSER PREVIEW';
const twin=$('#twin-canvas'), cams=new Map(), sliders=[];
let scene;
try {scene=buildScene({lite});}catch(err){sceneStatus.textContent='WebGL unavailable: '+err.message;throw err;}

for(const name of scene.feeds.keys()){
  const card=document.createElement('article');card.className='feed';
  const heading=document.createElement('label');heading.textContent=name;
  const type=document.createElement('small');type.textContent='SIM PREVIEW';heading.append(type);
  const canvas=document.createElement('canvas');canvas.setAttribute('aria-label',name+' simulated camera');card.append(heading,canvas);
  $('#feeds').append(card);cams.set(name,canvas);
}
const feedEntries=[...cams];
const hud=Object.fromEntries(['gamepad','mode','vx','vy','yaw','tcp'].map(id=>[id,$('#'+id)]));
const wheelRows=['Front left','Front right','Rear left','Rear right'].map(name=>{
  const row=document.createElement('div');row.className='wheel';row.textContent=name;
  const number=document.createElement('span');row.append(number);$('#wheels').append(row);return number;
});
let view='drive',mode='drive',armView='ik',paused=false;
if(lite) $('#feed-panel').hidden=true;
const clear=()=>{keys.clear();controller.stop();ros?.clear();rumble.stop();};
const editingSetup=suspensionSettings($('#shock-setup'),remote,clear);
const resetButton=$('#reset-position'), resetNote=$('#reset-note');
let resettingPosition=false;
resetButton.onclick=async()=>{
  if(resettingPosition)return;
  clear();
  resettingPosition=resetButton.disabled=true;
  resetNote.textContent='Returning to start…';
  try{
    if(ros){
      const reply=await fetch('./api/sim/reset-position',{method:'POST',
        headers:{'Content-Type':'application/json'},body:'{}',signal:AbortSignal.timeout(7000)});
      if(reply.status===404)throw Error('Restart this Gazebo session to use Reset position.');
      const result=await reply.json();
      if(!reply.ok||!result.ok)throw Error(result.error??'Position reset failed.');
    }else{
      Object.assign(state,{x:0,y:0,z:state.terrain==='mdrs-practice'?previewGround(mdrs,0,0):0,
        heading:0,body_roll:0,body_pitch:0,twist:[0,0,0],wheels:swerve(idle()).modules});
    }
    resetNote.textContent='Back at the start.';
  }catch(error){resetNote.textContent=error.message;}
  finally{
    clear();
    resettingPosition=resetButton.disabled=false;
  }
};
function pickView(next){
  view=next;$('main').dataset.view=next;
  $('#heading').textContent={drive:'Drive station',arm:'Arm station',cameras:'Camera wall'}[next];
  if(next!=='cameras'){
    const detailed=next==='arm';
    $('#twin-title').textContent=detailed?'Arm bench':'Rover twin';
    $('#twin-spec').textContent=detailed?'0596 ARM · FULL CAD':'LOW-POLY ARM · DRV-0706 CHASSIS';
    twin.setAttribute('aria-label',detailed?'Detailed 3D rover arm in its base frame':'Interactive 3D rover twin');
    sceneStatus.textContent=detailed?'Loading full arm CAD…':'Loading rover…';
    (detailed?scene.loadArm():scene.ready).then(()=>{
      if(view===next)sceneStatus.textContent=detailed?'Full arm CAD loaded':'DRV-0706 rover and low-poly arm loaded';
    }).catch(err=>{
      if(view===next)sceneStatus.textContent='Mesh load failed: '+err.message;
    });
  }
  $$('#drive-card,#arm-card,#camera-card').forEach(e=>e.hidden=e.id!==next+'-card');
  $('#twin').hidden=next==='cameras';$('#feed-panel').hidden=next==='arm'||(lite&&next==='drive');
  $$('[data-view]').forEach(b=>b.setAttribute('aria-pressed',b.dataset.view===next));
}
$$('[data-view]').forEach(b=>b.onclick=()=>{
  const next=b.dataset.view;
  if(next!=='cameras'){controller.setMode(next);mode=next;clear();}
  pickView(next);
});
pickView(view);
$$('[data-arm]').forEach(b=>b.onclick=()=>{
  armView=b.dataset.arm;$('#ik').hidden=armView!=='ik';$('#fk').hidden=armView!=='fk';
  $$('[data-arm]').forEach(c=>c.setAttribute('aria-pressed',c===b));
});
$('#hold').onclick=()=>{
  paused=!paused;clear();$('#hold').textContent=paused?'Resume sim':'Pause sim';
  $$('[data-manual]').forEach(e=>e.disabled=paused);
};

const bounds=jointBounds(scene.chain);
const labels=['Base yaw','Shoulder (from vertical)','Elbow','Forearm roll','Wrist pitch','Wrist roll'];
scene.chain.forEach((joint,i)=>{
  const row=document.createElement('label');row.className='slider';
  const label=document.createElement('span');label.textContent=labels[i];
  const {min,max,zero}=bounds[i];
  const angleDisplay=q=>degrees(q-zero);
  const input=document.createElement('input');Object.assign(input,{type:'range',min:String(Math.round(angleDisplay(min))),max:String(Math.round(angleDisplay(max))),step:'.25',value:String(angleDisplay(state.q[i]))});input.dataset.manual='';
  input.setAttribute('aria-label',labels[i]+' degrees');
  const output=document.createElement('output');row.append(label,input,output);$('#arm-joints').append(row);
  input.oninput=()=>{if(!input.disabled&&!paused){const value=clamp(zero+rad(Number(input.value)),min,max);
    if(ros)ros.event({kind:'fk',joint:i,value});
    else {state.q[i]=value;state.limited=false;}}};
  sliders.push({input,output,angleDisplay});
});
const headTarget=$('#head-target'),gripTarget=$('#grip-target');
headTarget.oninput=()=>{
  if(!headTarget.disabled)ros?.event({kind:'head',value:clamp(rad(Number(headTarget.value)),-Math.PI/2,0)});
};
gripTarget.oninput=()=>{
  if(!gripTarget.disabled)ros?.event({kind:'grip',value:clamp(Number(gripTarget.value)/100,0,1)});
};
function feedbackLabel(element,label){
  if(element.textContent!==label)element.textContent=label;
}
function toolFeedback(active,fresh,pad){
  const installed=fresh&&Number.isFinite(state.head_rad)&&Number.isFinite(state.grip);
  headTarget.disabled=gripTarget.disabled=!active||mode!=='arm'||!installed;
  if(installed){
    if(document.activeElement!==headTarget)headTarget.value=degrees(state.head_rad);
    if(document.activeElement!==gripTarget)gripTarget.value=state.grip*100;
    $('#head-angle').textContent=degrees(state.head_rad).toFixed(1)+'°';
    $('#jaw-opening').textContent=Math.round(state.grip*100)+'%';
  }else{
    $('#head-angle').textContent='—';$('#jaw-opening').textContent='—';
  }
  feedbackLabel($('#effector-status'),ros&&!fresh?'Waiting for Gazebo feedback.':
    installed?'Measured joint position and jaw opening.':'Requires the Gazebo gripper profile.');
  const live=fresh&&validContact(state.contact);
  $('#contact-force').textContent=live?state.contact.force_n.toFixed(1)+' N':'—';
  $('#contact-current').textContent=live?state.contact.current_a.toFixed(2)+' A':'—';
  let message;
  if(ros&&!fresh)message='Gazebo connection stale. Rumble is off.';
  else if(!state.contact)message='Requires the Gazebo contact profile.';
  else if(!live)message='No fresh pad contact. Rumble is off.';
  else if(!rumbleEnabled.checked)message='Simulated load and current. Rumble is off.';
  else if(!pad)message='Simulated load and current. Connect a gamepad for rumble.';
  else if(!supportsRumble(pad))message='Gamepad vibration is unavailable in this browser.';
  else message='Simulated load and current. Rumble is ready in Arm mode.';
  feedbackLabel($('#contact-status'),message);
}
function jog(values,roll=0,forearm=0,grip=0){
  if(paused)return;
  if(values.some(Boolean)||roll||forearm){
    const result=stepIK(scene.chain,state.q,new Vector3(...values),roll,forearm,bounds);
    state.q=result.q;state.limited=result.limited;
  }
  state.grip=clamp(state.grip+grip,0,1);
}
function manualJog(delta, roll=0, forearm=0, grip=0) {
  if (paused||resettingPosition) return;
  if (ros) ros.event({kind:'nudge',delta,roll,forearm,grip});
  else jog(delta,roll,forearm,grip);
}
function nudge(target,label,fn){
  const row=document.createElement('div');row.className='nudge';
  const name=document.createElement('span');name.textContent=label;row.append(name);
  for(const direction of [-1,1]){
    const b=document.createElement('button');b.type='button';b.textContent=direction<0?'−':'+';b.dataset.manual='';
    b.setAttribute('aria-label',label+(direction<0?' negative nudge':' positive nudge'));b.onclick=()=>fn(direction);row.append(b);
  }
  $(target).append(row);
}
['X · Forward','Y · Left','Z · Up'].forEach((label,i)=>nudge('#nudges',label,s=>manualJog([0,1,2].map(j=>i===j?s*.005:0))));
nudge('#trims','Forearm roll',s=>manualJog([0,0,0],0,s*rad(1)));
nudge('#trims','Wrist roll',s=>manualJog([0,0,0],s*rad(1)));
nudge('#trims','Gripper',s=>manualJog([0,0,0],0,0,s*.05));

document.addEventListener('keydown',e=>{
  if(e.target instanceof HTMLInputElement||e.ctrlKey||e.metaKey||e.altKey||e.repeat)return;
  const key=e.key.toLowerCase();
  if(['w','a','s','d','q','e'].includes(key)){keys.add(key);e.preventDefault();}
});
document.addEventListener('keyup',e=>keys.delete(e.key.toLowerCase()));
addEventListener('blur',clear);document.addEventListener('visibilitychange',clear);
addEventListener('gamepaddisconnected',clear);
twin.onpointerdown=e=>twin.setPointerCapture(e.pointerId);
twin.onpointermove=e=>{if(twin.hasPointerCapture(e.pointerId))scene.orbit(e.movementX,e.movementY,view);};
twin.addEventListener('wheel',e=>{if(e.ctrlKey)return;e.preventDefault();scene.zoom(e.deltaY,view);},{passive:false});

function update(t){
  const dt=Math.min(.04,(t-(update.previous??t))/1000);
  update.previous=t;
  const pads=[...(navigator.getGamepads?.()??[])].filter(Boolean);
  const pad=pads.find(p=>p.mapping==='standard');
  const fresh=Boolean(ros&&ros.fresh(t));
  const active=!resettingPosition&&!editingSetup()&&!paused&&!document.hidden&&document.hasFocus()&&(!ros||fresh);
  const result=controller.update(pad,active);
  if(mode!==result.mode){mode=result.mode;if(view!=='cameras')pickView(mode);}
  rumble.update(t,pad,state.contact,active&&fresh&&!result.locked&&mode==='arm'&&view==='arm'&&rumbleEnabled.checked);
  let out=result.out;
  if(active&&!pad&&keys.size&&mode==='drive'){
    const pressed=k=>+keys.has(k);
    const x=pressed('w')-pressed('s'),y=pressed('a')-pressed('d');
    const magnitude=Math.max(1,Math.hypot(x,y));
    out={...idle(),x:.65*x/magnitude,y:.65*y/magnitude,w:.8*(pressed('q')-pressed('e'))};
  }
  if(ros){
    void ros.update(t,active?mode:'stop',out);
  }else{
    const body={...out,x:ARM_FRONT*out.x,y:ARM_FRONT*out.y};
    const {modules,scale}=swerve(body,state.wheels.map(w=>w.angle));
    state.wheels=advanceRoll(modules,state.wheels,dt);
    const cos=Math.cos(state.heading),sin=Math.sin(state.heading);
    const dx=(cos*body.x-sin*body.y)*dt*scale;
    const dy=(sin*body.x+cos*body.y)*dt*scale;
    const x=state.x,y=state.y,desert=state.terrain==='mdrs-practice';
    [state.x,state.y]=desert?movePreview(mdrs,x,y,dx,dy):[x+dx,y+dy];
    state.z=desert?previewGround(mdrs,state.x,state.y):0;
    state.heading+=out.w*dt*scale;
    state.twist=dt>0?[(cos*(state.x-x)+sin*(state.y-y))/dt,
      (-sin*(state.x-x)+cos*(state.y-y))/dt,out.w*scale]:[0,0,0];
    jog([out.dx*dt,out.dy*dt,out.dz*dt],out.roll*dt,out.forearm*dt,out.grip*dt);
  }
  const due=t-(update.lastHud??-Infinity)>=85;
  if(due){
    update.lastHud=t;
    hud.gamepad.textContent=pad?(result.locked?'Center sticks':'Gamepad ready'):(pads.length?'Unsupported mapping':'No gamepad');
    hud.mode.textContent=paused?'PAUSED':ros&&!ros.fresh(t)?'ROS LINK OFFLINE':mode.toUpperCase()+' INPUT';
    const [vx,vy,w]=state.twist??[0,0,0];
    hud.vx.textContent=(ARM_FRONT*vx).toFixed(2)+' m/s';
    hud.vy.textContent=(ARM_FRONT*vy).toFixed(2)+' m/s';
    hud.yaw.textContent=degrees(w).toFixed(1)+'°/s';
    [...state.wheels].reverse().forEach(({angle,speed},i)=>{
      const bump=state.suspension?.travel_m?.[state.wheels.length-1-i];
      const stroke=Number.isFinite(bump)?' / '+(bump>0?'+':'')+Math.round(bump*1000)+' mm':'';
      wheelRows[i].textContent=degrees(angle).toFixed(0)+'° / '+speed.toFixed(2)+' m/s'+stroke;
    });
    toolFeedback(active,fresh,pad);
    sliders.forEach(({input,output,angleDisplay},i)=>{
      input.disabled=!active||mode!=='arm';
      if(document.activeElement!==input)input.value=angleDisplay(state.q[i]);
      output.textContent=angleDisplay(state.q[i]).toFixed(1)+'°';
    });
    const tip=fk(scene.chain,state.q).point.toArray().map(x=>x.toFixed(3));
    hud.tcp.textContent='Arm-base XYZ '+tip.join(' / ')+' m · grip '+Math.round(state.grip*100)+'%'+(state.limited?' · reach limited':'');
  }
  if(!document.hidden && t-(update.lastDraw??-Infinity)>=40){
    update.lastDraw=t;
    const preview=new Map();
    if(view==='cameras'||(view==='drive'&&!lite)){
      update.camera=((update.camera??-1)+1)%feedEntries.length;
      preview.set(...feedEntries[update.camera]);
    }
    scene.draw(state,view==='cameras'?null:twin,preview,view,rosCameras);
    if(ros&&rosCameras)ros.capture(t,scene.capture);
  }
  requestAnimationFrame(update);
}
requestAnimationFrame(update);
