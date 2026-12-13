import {Vector3} from 'three';
import {rosClient} from './ros_client.js';
import {suspensionSettings} from './suspension-settings.js';
import {mergeSuspension} from './suspension-telemetry.js';
import {actuator,contactRumble,supportsRumble,validContact} from './contact.js';
import {DUALSENSE_USB,dualSenseRumble,isDualSense} from './dualsense-rumble.js';
import {buildScene} from './scene.js';
import mdrs from '../gazebo/terrain/mdrs/practice.json';
import {ARM_FRONT,movePreview,previewGround} from './terrain_preview.js';
import {advanceRoll,clamp,createController,idle,limits,swerve} from './controls.js';
import {fk,jointBounds,stepIK,jogWithAttitude,toolReactionTorques,armGravityTorques,floorPressure} from './arm.js';
import {createArmActuator} from './arm-actuator.js';
import {clipAtFloor,lowestEndEffector,PRACTICE_FLOOR_Z,PRACTICE_READY} from './ee-floor.js';
import {practiceGripLoad,practiceImpact} from './practice-feedback.js';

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
const homeArm=(rock=1)=>({practice:true,q:PRACTICE_READY[rock].slice(),head_rad:0,grip:1,jaw_slide_m:[0,0],limited:false});
const localArm=homeArm(),plant=createArmActuator(localArm.q);
let commandQ=localArm.q.slice(),attitude=null,jogging=false,r1=false,groundForce=0;
let actuatorSample=plant.sample();
const motorToggle=$('#arm-actuators'),outputEncoder=$('#output-encoder'),attitudeToggle=$('#attitude-hold'),
  precision=$('#precision-clutch'),surface=$('#surface-pressure'),floorCap=$('#floor-cap');
const actuatorTable=$('#actuator-readout');
const actuatorRows=['J1 · Base','J2 · Shoulder','J3 · Elbow','J4 · Forearm','J5 · Pitch','J6 · Wrist'].map(name=>{
  const row=actuatorTable.tBodies[0].insertRow();
  row.insertCell().textContent=name;
  return Array.from({length:3},()=>row.insertCell());
});
function holdCommand(){
  commandQ=localArm.q.slice();attitude=null;jogging=false;groundForce=0;
  plant.reset(commandQ);actuatorSample=plant.sample();
}
motorToggle.onchange=()=>{
  holdCommand();
  actuatorTable.hidden=outputEncoder.disabled=!motorToggle.checked;
};
attitudeToggle.onchange=()=>{attitude=null;};
floorCap.oninput=()=>{$('#floor-cap-value').textContent=floorCap.value+' N';};
let practiceMode=true, gripActual=1, floorLimited=false;
let rosCameras=false;
const ros=remote ? rosClient(feedback=>{
  Object.assign(state,feedback,{contact:feedback.contact??null,head_rad:feedback.head_rad??null,jaw_slide_m:feedback.jaw_slide_m??null,suspension:mergeSuspension(state.suspension??null,feedback.suspension)});
  rosCameras=feedback.cameras===true;
}) : null;
const rumble=contactRumble(),impact=practiceImpact();
const rumbleEnabled=$('#rumble-enabled'),rumbleResult=$('#rumble-result');
let usb=null,usbMotor=null,testingMotor=null,testing=false;
const sensedPad=()=>[...(navigator.getGamepads?.()??[])].find(p=>p?.mapping==='standard');
const rumblePad=pad=>usb?.opened&&isDualSense(pad)
  ?{index:pad.index,id:pad.id+' USB',vibrationActuator:usbMotor}:pad;
function stopRumble(){
  rumble.stop();
  if(testingMotor?.reset)void Promise.resolve(testingMotor.reset()).catch(()=>{});
  testingMotor=null;
}
rumbleEnabled.onchange=()=>{if(!rumbleEnabled.checked)stopRumble();};
const usbButton=$('#rumble-usb');
usbButton.hidden=!navigator.hid;
navigator.hid?.addEventListener('disconnect',event=>{
  if(event.device===usb){
    stopRumble();usb=null;usbMotor=null;
    usbButton.textContent='Enable DualSense USB';
    rumbleResult.textContent='DualSense USB disconnected.';
  }
});
async function testRumble(motor){
  if(testing)return;
  if(!motor){rumbleResult.textContent='Chrome has no rumble output for this gamepad. For a wired DualSense, enable USB above.';return;}
  rumble.stop();testing=true;testingMotor=motor;
  rumbleResult.textContent='Sending a full-strength test pulse…';
  try{
    if(motor.playEffect){
      const status=await motor.playEffect('dual-rumble',{duration:450,startDelay:0,weakMagnitude:1,strongMagnitude:1});
      if(status==='preempted')throw Error('Vibration was interrupted.');
    }else await motor.pulse(1,450);
    await new Promise(resolve=>setTimeout(resolve,450));
    if(testingMotor===motor)rumbleResult.textContent='Test sent. Did you feel the pulse?';
  }catch(error){
    rumbleResult.textContent=(error.message||'Chrome rejected the pulse.')+' For a wired DualSense, try USB above.';
  }finally{testing=false;testingMotor=null;}
}
$('#rumble-test').onclick=()=>void testRumble(actuator(rumblePad(sensedPad())));
usbButton.onclick=async()=>{
  if(testing)return;
  usbButton.disabled=true;
  try{
    const [device]=await navigator.hid.requestDevice({filters:[DUALSENSE_USB]});
    if(!device)return;
    const motor=dualSenseRumble(device);
    if(!device.opened)await device.open();
    stopRumble();usb=device;usbMotor=motor;
    usbButton.textContent='Reconnect DualSense USB';
    await testRumble(motor);
  }catch(error){rumbleResult.textContent=error.message||'Cannot open DualSense USB.';}
  finally{usbButton.disabled=false;}
};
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
const feedEntries=[...cams],practiceCams=new Map();
for(const name of scene.practiceFeedNames){
  const card=document.createElement('article');card.className='feed';
  const label=document.createElement('label');label.textContent=name;
  const marker=document.createElement('small');marker.textContent='PRACTICE';label.append(marker);
  const canvas=document.createElement('canvas');
  if(name==='Arm camera')canvas.className='arm-camera-preview';
  canvas.setAttribute('aria-label',name==='Arm camera'?'Arm-mounted practice camera':name+' practice camera');
  card.append(label,canvas);$('#practice-images').append(card);practiceCams.set(name,canvas);
}
const practiceEntries=[...practiceCams];
const hud=Object.fromEntries(['gamepad','mode','vx','vy','yaw','tcp'].map(id=>[id,$('#'+id)]));
const wheelRows=['Front left','Front right','Rear left','Rear right'].map(name=>{
  const row=document.createElement('div');row.className='wheel';row.textContent=name;
  const number=document.createElement('span');row.append(number);$('#wheels').append(row);return number;
});
let view='drive',mode='drive',armView='ik',paused=false;
const inPractice=()=>view==='arm'&&practiceMode;
const armState=()=>inPractice()?localArm:state;
$('#live-source').hidden=!remote;
$('#practice-source').onclick=()=>{practiceMode=true;clear();pickView('arm');};
$('#live-source').onclick=()=>{practiceMode=false;clear();pickView('arm');};
$('#practice-open').onclick=()=>{if(!paused)localArm.grip=1;};
$('#practice-close').onclick=()=>{if(!paused)localArm.grip=0;};
const tofLight=$('#tof-light');
const tofLabels={green:'Target closer than 75% of the jaw-tip distance',yellow:'Target between 75% of the jaw-tip distance and 7.5 cm past the tips',red:'No target in range'};
const alignButtons=$$('[data-practice-rock]');
function alignPractice(rock){
  Object.assign(localArm,homeArm(rock));gripActual=1;floorLimited=false;holdCommand();clear();
}
alignButtons.forEach(button=>button.onclick=()=>{
  if(!paused&&scene.heldRock()<0)alignPractice(Number(button.dataset.practiceRock));
});
$('#practice-reset').onclick=()=>{scene.resetRocks();alignPractice(1);};
if(lite) $('#feed-panel').hidden=true;
const clear=()=>{
  keys.clear();controller.stop();ros?.clear();stopRumble();impact.clear();r1=false;
  commandQ=localArm.q.slice();jogging=false;attitude=null;groundForce=0;
  if(motorToggle.checked)plant.constrain?.(commandQ);
};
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
  const practice=inPractice();
  $('main').dataset.practice=String(practice);
  $('#sim-label').textContent=practice?'ARM PRACTICE':remote?'GAZEBO PHYSICS':'BROWSER PREVIEW';
  $('#practice-feeds').hidden=$('#rock-practice-controls').hidden=$('#practice-tof').hidden=$('#advanced-arm').hidden=!practice;
  $('#practice-source').setAttribute('aria-pressed',String(practiceMode));
  $('#live-source').setAttribute('aria-pressed',String(!practiceMode));
  const detailed=next==='arm';
  $('#heading').textContent=detailed?'Arm station':'Drive station';
  $('#twin-title').textContent=practice?'Rock pickup':detailed?'Arm bench':'Rover twin';
  $('#twin-spec').textContent=detailed?'0596 ARM · FULL CAD':'LOW-POLY ARM · DRV-0706 CHASSIS';
  twin.setAttribute('aria-label',detailed?'Detailed 3D rover arm in its base frame':'Interactive 3D rover twin');
  sceneStatus.textContent=detailed?'Loading full arm CAD…':'Loading rover…';
  (detailed?scene.loadArm():scene.ready).then(()=>{
    if(view===next)sceneStatus.textContent=inPractice()?'Three practice rocks · simplified grasp physics':detailed?'Full arm CAD loaded':'DRV-0706 rover and low-poly arm loaded';
  }).catch(err=>{
    if(view===next)sceneStatus.textContent='Mesh load failed: '+err.message;
  });

  $$('#drive-card,#arm-card').forEach(e=>e.hidden=e.id!==next+'-card');
  $('#feed-panel').hidden=detailed||lite;
  $$('[data-view]').forEach(b=>b.setAttribute('aria-pressed',b.dataset.view===next));
}
$$('[data-view]').forEach(b=>b.onclick=()=>{
  const next=b.dataset.view;
  controller.setMode(next);mode=next;clear();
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
    if(ros&&!inPractice())ros.event({kind:'fk',joint:i,value});
    else {
      const pose=armState(), q=(inPractice()&&motorToggle.checked?commandQ:pose.q).slice();q[i]=value;
      if(inPractice()){
        attitude=null;
        if(motorToggle.checked)commandQ=q;
        else movePractice(q);
      }else pose.q=q;
      pose.limited=false;
    }}};
  sliders.push({input,output,angleDisplay});
});
function movePractice(q=localArm.q,head=localArm.head_rad,grip=gripActual,dt=.04){
  const changedPose=q.some((value,i)=>value!==localArm.q[i])||head!==localArm.head_rad;
  const before=[...localArm.q,localArm.head_rad,gripActual];
  const result=clipAtFloor(scene.chain,before,[...q,head,grip],scene.practiceJawSlides);
  localArm.q=result.motion.slice(0,6);
  localArm.head_rad=result.motion[6];
  gripActual=result.motion[7];
  localArm.jaw_slide_m=[.04*(1-gripActual),.04*(1-gripActual)];
  if(result.blocked){
    if(!floorLimited)impact.strike(performance.now(),result.downwardM/Math.max(dt,.001));
    floorLimited=true;
  }
  else if(changedPose)floorLimited=false;
  return result.blocked;
}
const headTarget=$('#head-target'),gripTarget=$('#grip-target');
headTarget.oninput=()=>{
  if(headTarget.disabled)return;
  const value=clamp(rad(Number(headTarget.value)),-Math.PI/2,0);
  if(inPractice()){movePractice(localArm.q,value);attitude=null;}
  else ros?.event({kind:'head',value});
};
gripTarget.oninput=()=>{
  if(gripTarget.disabled)return;
  const value=clamp(Number(gripTarget.value)/100,0,1);
  if(inPractice())localArm.grip=value;
  else ros?.event({kind:'grip',value});
};
function feedbackLabel(element,label){
  if(element.textContent!==label)element.textContent=label;
}
function toolFeedback(active,fresh,pad,load){
  if(inPractice()){
    headTarget.disabled=gripTarget.disabled=!active;
    if(document.activeElement!==headTarget)headTarget.value=degrees(localArm.head_rad);
    if(document.activeElement!==gripTarget)gripTarget.value=100*localArm.grip;
    $('#head-angle').textContent=degrees(localArm.head_rad).toFixed(1)+'°';
    $('#jaw-opening').textContent=Math.round(100*(1-scene.practiceJawSlides(gripActual).reduce((a,b)=>a+b,0)/.08))+'%';
    feedbackLabel($('#effector-status'),'Practice head and jaws. No hardware link.');
    $('#contact-force').textContent=load?load.force_n.toFixed(1)+' N':'-';
    $('#contact-current').textContent=load?load.current_a.toFixed(2)+' A':'-';
    const source=floorLimited?'Ground contact':load?'Rock grip':'No contact';
    const haptic=!rumbleEnabled.checked?'rumble off':supportsRumble(pad)?'simulated rumble':'connect a rumble-capable gamepad';
    feedbackLabel($('#contact-status'),source+' · '+haptic+'.');
    const held=scene.heldRock();
    alignButtons.forEach(button=>button.disabled=paused||held>=0);
    actuatorTable.hidden=!motorToggle.checked;
    feedbackLabel($('#advanced-state'),motorToggle.checked
      ?'Simulated bus '+actuatorSample.busVolts.toFixed(1)+' V · estimated MA600 feedback'
      :'Ideal kinematics. Actuator estimates are simulation only.');
    feedbackLabel($('#advanced-load'),surface.checked||motorToggle.checked?'Estimated ground reaction '+groundForce.toFixed(1)+' N':'');
    if(motorToggle.checked&&$('#advanced-arm').open)actuatorRows.forEach(([angle,current,temp],i)=>{
      angle.textContent=degrees(actuatorSample.estimateQ[i]-bounds[i].zero).toFixed(2)+'°';
      current.textContent=Math.abs(actuatorSample.currentA[i]).toFixed(2)+' A';
      temp.textContent=actuatorSample.temperatureC[i].toFixed(1)+' °C';
    });
    feedbackLabel($('#practice-status'),floorLimited?'Ground contact. Raise the tool to continue.':localArm.limited?'Arm reach limit. Move inward or change the wrist angle.':held<0?'Open above a rock, lower the jaws, then close.':'Rock '+(held+1)+' held. Lift or open to release.');
    return;
  }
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
function jog(values,roll=0,forearm=0,grip=0,dt=.04){
  if(paused)return;
  const pose=armState();
  if(values.some(Boolean)||roll||forearm){
    const practice=inPractice(),dynamic=practice&&motorToggle.checked;
    const tool=practice?scene.practiceTcp(localArm.head_rad):null;
    const seed=dynamic?commandQ:pose.q;
    const delta=new Vector3(...values);
    if(practice&&precision.checked){delta.multiplyScalar(.10);roll*=.10;forearm*=.10;}
    if(practice&&surface.checked&&delta.z<0){
      const gap=lowestEndEffector(scene.chain,[...pose.q,pose.head_rad,gripActual],scene.practiceJawSlides)-PRACTICE_FLOOR_Z;
      if(gap<.025)delta.z*=clamp(gap/.025,.18,1);
    }
    const maintain=practice&&attitudeToggle.checked&&!roll&&!forearm;
    if(maintain&&!attitude)attitude=fk(scene.chain,seed).orientation;
    if(!maintain)attitude=null;
    const result=maintain?jogWithAttitude(scene.chain,seed,delta,attitude,bounds,tool)
      :stepIK(scene.chain,seed,delta,roll,forearm,bounds,tool);
    if(dynamic){
      // Limit joystick setpoint lead; repeated input cannot queue a long move.
      const lead=.16;
      if(result.q.every((q,i)=>Math.abs(q-pose.q[i])<=lead||Math.abs(q-pose.q[i])<=Math.abs(seed[i]-pose.q[i]))){
        commandQ=result.q;
      }
    }else if(practice)movePractice(result.q,localArm.head_rad,gripActual,dt);
    else pose.q=result.q;
    pose.limited=result.limited;
  }
  pose.grip=clamp(pose.grip+grip,0,1);
}
function manualJog(delta, roll=0, forearm=0, grip=0) {
  if (paused||resettingPosition) return;
  if (ros&&!inPractice()) ros.event({kind:'nudge',delta,roll,forearm,grip});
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
  const active=!resettingPosition&&!editingSetup()&&!paused&&!document.hidden&&document.hasFocus()&&(inPractice()||!ros||fresh);
  const result=controller.update(pad,active);
  if(mode!==result.mode){mode=result.mode;pickView(mode);}
  const practice=inPractice();
  const load=practice?practiceGripLoad(scene.practiceGraspOpening(),gripActual):null;
  const sample=practice?(impact.sample(t)??load):state.contact;
  const output=rumblePad(pad);
  if(!testing)rumble.update(t,output,sample,active&&(practice||fresh)&&!result.locked&&mode==='arm'&&view==='arm'&&rumbleEnabled.checked);
  let out=result.out;
  if(active&&!pad&&keys.size&&mode==='drive'){
    const pressed=k=>+keys.has(k);
    const x=pressed('w')-pressed('s'),y=pressed('a')-pressed('d');
    const magnitude=Math.max(1,Math.hypot(x,y));
    out={...idle(),x:.65*x/magnitude,y:.65*y/magnitude,w:.8*(pressed('q')-pressed('e'))};
  }
  if(inPractice()){
    if(ros)void ros.update(t,'stop',idle());
    const pressed=Boolean(active&&!result.locked&&pad?.buttons?.[5]?.pressed);
    if(pressed&&!r1)precision.checked=!precision.checked;
    r1=pressed;
    const stick=Boolean(out.dx||out.dy||out.dz||out.roll||out.forearm);
    if(motorToggle.checked&&jogging&&!stick){commandQ=localArm.q.slice();attitude=null;}
    jogging=stick;
    jog([out.dx*dt,out.dy*dt,out.dz*dt],out.roll*dt,out.forearm*dt,out.grip*dt,dt);
    if(active&&dt>0){
      const tool=scene.practiceTcp(localArm.head_rad);
      const gap=lowestEndEffector(scene.chain,[...localArm.q,localArm.head_rad,gripActual],scene.practiceJawSlides)-PRACTICE_FLOOR_Z;
      const touch=floorLimited&&gap<.0015;
      groundForce=floorPressure(groundForce,-out.dz*(precision.checked ? .10 : 1),touch,surface.checked?+floorCap.value:20,dt);
      const requestedGrip=gripActual+clamp(localArm.grip-gripActual,-dt,dt);
      if(motorToggle.checked){
        const loadsNm=armGravityTorques(scene.chain,localArm.q,tool,scene.heldRock()>=0);
        if(groundForce>.01)toolReactionTorques(scene.chain,localArm.q,tool,groundForce)
          .forEach((n,i)=>loadsNm[i]+=n);
        const next=plant.step({targetQ:commandQ,dt,loadsNm,bounds,outputFeedback:outputEncoder.checked});
        if(movePractice(next.q,localArm.head_rad,requestedGrip,dt)){
          commandQ=localArm.q.slice();
          plant.constrain?.(commandQ);
        }
        actuatorSample=plant.sample();
      }else if(requestedGrip!==gripActual)movePractice(localArm.q,localArm.head_rad,requestedGrip,dt);
    }
  }else if(ros){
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
    hud.mode.textContent=paused?'PAUSED':ros&&!inPractice()&&!ros.fresh(t)?'ROS LINK OFFLINE':mode.toUpperCase()+' INPUT';
    const [vx,vy,w]=state.twist??[0,0,0];
    hud.vx.textContent=(ARM_FRONT*vx).toFixed(2)+' m/s';
    hud.vy.textContent=(ARM_FRONT*vy).toFixed(2)+' m/s';
    hud.yaw.textContent=degrees(w).toFixed(1)+'°/s';
    [...state.wheels].reverse().forEach(({angle,speed},i)=>{
      const bump=state.suspension?.travel_m?.[state.wheels.length-1-i];
      const stroke=Number.isFinite(bump)?' / '+(bump>0?'+':'')+Math.round(bump*1000)+' mm':'';
      wheelRows[i].textContent=degrees(angle).toFixed(0)+'° / '+speed.toFixed(2)+' m/s'+stroke;
    });
    toolFeedback(active,fresh,output,load);
    const shown=armState();
    sliders.forEach(({input,output,angleDisplay},i)=>{
      input.disabled=!active||mode!=='arm';
      if(document.activeElement!==input)input.value=angleDisplay(practice&&motorToggle.checked?commandQ[i]:shown.q[i]);
      output.textContent=angleDisplay(shown.q[i]).toFixed(1)+'°';
    });
    const tip=fk(scene.chain,shown.q,inPractice()?scene.practiceTcp(localArm.head_rad):null).point.toArray().map(x=>x.toFixed(3));
    hud.tcp.textContent='Arm-base XYZ '+tip.join(' / ')+' m · grip '+Math.round(shown.grip*100)+'%'+(shown.limited?' · reach limited':'');
  }
  if(!document.hidden && t-(update.lastDraw??-Infinity)>=40){
    const elapsed=Math.min(.08,(t-(update.lastDraw??t))/1000);
    update.lastDraw=t;
    const preview=new Map();
    if(inPractice()){
      update.practiceCamera=((update.practiceCamera??-1)+1)%practiceEntries.length;
      preview.set(...practiceEntries[update.practiceCamera]);
    }else if(view==='drive'&&!lite){
      update.camera=((update.camera??-1)+1)%feedEntries.length;
      preview.set(...feedEntries[update.camera]);
    }
    scene.draw(inPractice()?localArm:state,twin,preview,view,rosCameras,paused?0:elapsed);
    if(inPractice()){
      const band=scene.tofColor();
      if(band!==tofLight.dataset.band){
        tofLight.dataset.band=band;
        tofLight.setAttribute('aria-label',tofLabels[band]);
      }
    }
    if(ros&&rosCameras&&!inPractice())ros.capture(t,scene.capture);
  }
  requestAnimationFrame(update);
}
requestAnimationFrame(update);
