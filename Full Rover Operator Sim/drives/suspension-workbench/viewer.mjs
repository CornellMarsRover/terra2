import { SuspensionMath } from "./suspension-math.mjs";
import { loadDriveReference } from "./mesh.mjs";

const $ = id => document.getElementById(id);
const canvas = $('view'), overlay = $('labels'), ctx = overlay.getContext('2d');
const gl = canvas.getContext('webgl2',{antialias:true});
if (!gl) {
  $('hint').textContent = 'This viewer requires WebGL 2. Open this file in a browser with hardware acceleration enabled.';
  throw new Error('WebGL 2 unavailable');
}
const add = (a,b) => a.map((v,i)=>v+b[i]);
const sub = (a,b) => a.map((v,i)=>v-b[i]);
const mul = (a,s) => a.map(v=>v*s);
const dot = (a,b) => a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const cross = (a,b) => [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const norm = a => Math.hypot(...a);
const unit = a => mul(a,1/norm(a));
const mm = a => a.map(v=>(v*1000).toFixed(1)).join(', ');
let driveReference;
try {
  driveReference = await loadDriveReference();
} catch (error) {
  $('hint').textContent = error.message + ' Run the local server from the Drives README.';
  throw error;
}
const {centerSplit, bearings, positions, faces} = driveReference;
const presets = {iso:[.92,.49],end:[0,0],side:[Math.PI/2,0],top:[0,Math.PI/2]};
const states = {
  cad:{center:[-.014,-.058,.448],span:.72,yaw:.92,pitch:.49,zoom:1},
  linkage:{center:[.068,0,.048],span:.183,yaw:-1.16,pitch:.25,zoom:1},
};
let mode='cad', currentPick=null, marks=[], camera, pending=0;
function shader(type,source) {
  const obj=gl.createShader(type); gl.shaderSource(obj,source); gl.compileShader(obj);
  if(!gl.getShaderParameter(obj,gl.COMPILE_STATUS)) throw Error(gl.getShaderInfoLog(obj));
  return obj;
}
const program=gl.createProgram();
gl.attachShader(program,shader(gl.VERTEX_SHADER,`#version 300 es
layout(location=0) in vec3 position;
uniform mat4 projection;
out vec3 world;
void main(){world=position;gl_Position=projection*vec4(position,1.0);}`));
gl.attachShader(program,shader(gl.FRAGMENT_SHADER,`#version 300 es
precision highp float;
in vec3 world;
uniform vec3 tint;
uniform vec4 clipRect;
out vec4 color;
void main(){
  vec3 normal=normalize(cross(dFdx(world),dFdy(world)));
  if(world.x<clipRect.x||world.x>clipRect.y||world.y<clipRect.z||world.y>clipRect.w) discard;
  float shade=.46+.41*abs(dot(normal,normalize(vec3(.45,.31,.88))))+.13*abs(normal.z);
  color=vec4(tint*shade,1.);
}`));
gl.linkProgram(program);
if(!gl.getProgramParameter(program,gl.LINK_STATUS)) throw Error(gl.getProgramInfoLog(program));
gl.useProgram(program);
const uniforms=Object.fromEntries(['projection','tint','clipRect'].map(key=>[key,gl.getUniformLocation(program,key)]));
gl.enable(gl.DEPTH_TEST);
const meshVao=gl.createVertexArray(), dynamicVao=gl.createVertexArray();
function vertexBuffer(vao, data, usage) {
  gl.bindVertexArray(vao);
  const buffer=gl.createBuffer();
  gl.bindBuffer(gl.ARRAY_BUFFER,buffer);
  gl.bufferData(gl.ARRAY_BUFFER,data,usage);
  gl.enableVertexAttribArray(0);
  gl.vertexAttribPointer(0,3,gl.FLOAT,false,0,0);
  return buffer;
}
vertexBuffer(meshVao,positions,gl.STATIC_DRAW);
const indexBuffer=gl.createBuffer();
gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER,indexBuffer); gl.bufferData(gl.ELEMENT_ARRAY_BUFFER,faces,gl.STATIC_DRAW);
const dynamicBuffer=vertexBuffer(dynamicVao,0,gl.DYNAMIC_DRAW);
function crop() {
  const id=mode==='cad' ? $('corner').value : '';
  if(!id) return [-2,2,-2,2];
  const [x,y]=centerSplit;
  return [...(id[0]==='f'?[x,2]:[-2,x]),...(id[1]==='l'?[y,2]:[-2,y])];
}
function project(p) {
  const {right,up,eye,center,pixels,width,height}=camera;
  const d=sub(p,center);
  return [width/2+dot(d,right)*pixels,height/2-dot(d,up)*pixels,dot(d,eye)];
}
function line(a,b,color,width=2) {
  const p=project(a),q=project(b);
  ctx.strokeStyle=color;ctx.lineWidth=width;ctx.beginPath();ctx.moveTo(p[0],p[1]);ctx.lineTo(q[0],q[1]);ctx.stroke();
}
function mark(p,label,color,dx=10,dy=-9) {
  const [x,y]=project(p);
  ctx.fillStyle=color;ctx.strokeStyle='#17201b';ctx.lineWidth=2;ctx.beginPath();ctx.arc(x,y,4.5,0,2*Math.PI);ctx.fill();ctx.stroke();
  ctx.font='600 13px Arial';ctx.textBaseline='middle';ctx.lineWidth=4;ctx.strokeText(label,x+dx,y+dy);ctx.fillText(label,x+dx,y+dy);
}
function tube(a,b,r,tint) {
  const n=unit(sub(b,a)), u=unit(cross(n,Math.abs(n[2])>.9?[1,0,0]:[0,0,1])),v=cross(n,u), out=[];
  for(let i=0;i<16;i++) {
    const t=i*Math.PI/8, s=(i+1)*Math.PI/8;
    const p=add(mul(u,r*Math.cos(t)),mul(v,r*Math.sin(t)));
    const q=add(mul(u,r*Math.cos(s)),mul(v,r*Math.sin(s)));
    const pa=add(a,p),qa=add(a,q),pb=add(b,p),qb=add(b,q);
    out.push(...pa,...qa,...pb,...qa,...qb,...pb,...a,...qa,...pa,...b,...pb,...qb);
  }
  gl.bindVertexArray(dynamicVao);gl.bindBuffer(gl.ARRAY_BUFFER,dynamicBuffer);
  gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(out),gl.DYNAMIC_DRAW);
  gl.uniform3fv(uniforms.tint,tint);gl.drawArrays(gl.TRIANGLES,0,out.length/3);
}
const SM = SuspensionMath;
const springFields = [
  ['rate','Spring rate (N/mm)',0.1,100], ['preload','Preload (mm)',0,80],
  ['load','Corner load (N)',0,2000],
];
const geometryFields = [
  ['upperX','Upper eye outward (mm)',-100,100], ['upperZ','Upper eye up (mm)',35,230],
  ['lowerAlong','Lower eye along arm (mm)',35,250], ['lowerOffset','Lower eye normal to arm (mm)',-60,60],
  ['arm','Control-arm length (mm)',70,300], ['extended','Extended shock (mm)',65,300],
  ['compressed','Compressed shock (mm)',30,270],
];
const plotSpecs = [
  ['Shock compression (mm)','compression'], ['Vertical wheel force (N)','force'],
  ['Wheel stiffness (N/mm)','stiffness'], ['Motion ratio (shock / wheel)','ratio'],
  ['Spring energy from droop (J)','energy'],
];
const book = {input:{...SM.stock},baseline:SM.solve(SM.stock),variant:SM.solve(SM.stock),height:0,charts:[]};
const colors = {baseline:'#94c4e0',variant:'#bfe78f',cursor:'#f4d090'};
const fmt = (n,d=1) => Number.isFinite(n) ? n.toFixed(d) : '—';
const zero = () => book.baseline.start.hubZ;
const setups = () => [['baseline',book.baseline],['variant',book.variant]];
function chartBounds() {
  const {baseline:b,variant:v}=book;
  return [Math.min(b.start.hubZ,v.start?.hubZ??Infinity),Math.max(b.end.hubZ,v.end?.hubZ??-Infinity)];
}
function setWorkbenchTravel(relative) {
  const [min,max]=chartBounds();
  book.height=Math.max(min,Math.min(max,relative+zero()));
  $('travel').value=book.height-zero();
  $('travelValue').value=fmt(book.height-zero())+' mm';
  schedule();
}
function syncWorkbench() {
  const [min,max]=chartBounds();
  $('travel').min=min-zero();$('travel').max=max-zero();
  setWorkbenchTravel(book.height-zero());
  $('pin').disabled=!!book.variant.error;
  $('mountExample').disabled=book.baseline.p.lowerAlong+10>=book.baseline.p.arm;
  $('workbenchStatus').textContent=book.variant.error||
    (book.variant.stable.length>1?'This load has multiple stable ride heights.':'');
}
function solveVariant() {
  book.variant=SM.solve({...book.input});
  syncWorkbench();
}
function setupControls(container,fields) {
  for(const [key,label,min,max] of fields) {
    const field=document.createElement('label'),input=document.createElement('input');
    field.textContent=label;input.type='number';input.min=min;input.max=max;input.step='any';
    input.id='model-'+key;input.value=fmt(book.input[key],key==='rate'?4:2);
    input.oninput=()=>{
      if(input.value===''||!input.validity.valid) {
        book.variant={error:label+' must be between '+min+' and '+max+'.'};syncWorkbench();return;
      }
      book.input[key]=Number(input.value);solveVariant();
    };
    input.onchange=()=>{
      if(input.value===''||!input.validity.valid){input.value=book.input[key];solveVariant();}
    };
    field.append(input);$(container).append(field);
  }
}
function linkagePoints(model,q) {
  return {pivot:[0,0,0],top:[model.p.upperX/1000,0,model.p.upperZ/1000],
    bottom:[q.x/1000,0,q.y/1000],wheel:[q.hubX/1000,0,q.hubZ/1000]};
}
function workbenchWheelMarker() {
  for(const model of [book.variant,book.baseline]) {
    const q=SM.atHeight(model,book.height);
    if(q) return linkagePoints(model,q).wheel;
  }
  return null;
}
function ghostLinkage({pivot,top,bottom,wheel}) {
  ctx.setLineDash([5,4]);line(pivot,wheel,colors.baseline,4);line(top,bottom,colors.baseline,4);ctx.setLineDash([]);
}
function drawLinkage({pivot,top,bottom,wheel}) {
  tube(pivot,wheel,.0044,[.95,.56,.44]);tube(pivot,top,.0032,[.63,.70,.65]);
  const body=add(top,mul(sub(bottom,top),.55));
  tube(top,body,.007,[.81,.94,.54]);tube(body,bottom,.003,[.81,.94,.54]);
  for(const point of [pivot,top,bottom,wheel]) tube(add(point,[0,-.009,0]),add(point,[0,.009,0]),.0046,[.85,.89,.86]);
  mark(top,'Upper shock eye','#d1f2a7',11,-13);mark(bottom,'Lower shock eye','#d1f2a7',-96,20);
  mark(pivot,'Arm pivot','#ecf4ee',-60,18);mark(wheel,'Drag wheel','#8adff0',10,16);
}
function rows(id,fields,models) {
  $(id).innerHTML=fields.map(([label,get])=>'<tr><td>'+label+'</td>'+
    models.map(model=>'<td>'+get(model)+'</td>').join('')+'</tr>').join('');
}
function rideStatus(model) {
  if(model.error) return 'Invalid setup';
  if(model.ride) return fmt(model.ride.hubZ-zero())+' mm';
  if(model.stable.length>1) return 'Multiple equilibria';
  const force=model.samples.map(q=>q.force);
  if(model.p.load<Math.min(...force)) return 'At droop stop';
  if(model.p.load>Math.max(...force)) return 'At bump stop';
  return 'No stable equilibrium';
}
function renderWorkbench() {
  const models=[book.baseline,book.variant];
  const poses=models.map(m=>SM.atHeight(m,book.height));
  const [a,b]=poses.map((q,i)=>q&&linkagePoints(models[i],q));
  if(a&&b&&['top','bottom','wheel'].some(key=>norm(sub(a[key],b[key]))>.0001)) ghostLinkage(a);
  if(b||a) drawLinkage(b||a);
  const unit=(n,s,d=1)=>Number.isFinite(n)?fmt(n,d)+' '+s:'—';
  rows('numbers',[
    ['Arm angle',q=>q?unit(q.theta/SM.deg,'°'):'Outside travel'],
    ['Shock length',q=>unit(q?.ell,'mm')],['Shock compression',q=>unit(q?.compression,'mm')],
    ['Motion ratio',q=>fmt(q?.ratio,3)],['Wheel force',q=>unit(q?.force,'N')],
    ['Wheel stiffness',q=>unit(q?.stiffness,'N/mm',2)],['Spring energy',q=>unit(q?.energy,'J',2)],
  ],poses);
  rows('rideNumbers',[
    ['Applied load',m=>unit(m.p?.load,'N')],['Ride height',rideStatus],
    ['Bump left',m=>m.ride?unit(m.end.hubZ-m.ride.hubZ,'mm'):'—'],
    ['Droop left',m=>m.ride?unit(m.ride.hubZ-m.start.hubZ,'mm'):'—'],
    ['Total travel',m=>m.start?unit(m.end.hubZ-m.start.hubZ,'mm'):'—'],
    ['Full-stroke energy',m=>unit(m.end?.energy,'J',2)],
  ],models);
  for(const chart of book.charts) drawPlot(chart);
}
function drawPlot({surface,key}) {
  const w=surface.clientWidth,h=surface.clientHeight;
  if(!w||!h) return;
  const dpr=Math.min(devicePixelRatio,2);
  if(surface.width!==Math.round(w*dpr)||surface.height!==Math.round(h*dpr)){
    surface.width=Math.round(w*dpr);surface.height=Math.round(h*dpr);
  }
  const c=surface.getContext('2d');c.setTransform(dpr,0,0,dpr,0,0);c.clearRect(0,0,w,h);
  const x0=55,x1=w-12,y0=10,y1=h-26,[left,right]=chartBounds();
  const series=setups().filter(([,m])=>!m.error),values=series.flatMap(([,m])=>m.samples.map(q=>q[key]));
  if(key==='force') values.push(...series.map(([,m])=>m.p.load));
  const min=Math.min(0,...values),max=Math.max(1e-6,...values);
  const x=v=>x0+(v-left)/(right-left)*(x1-x0),y=v=>y1-(v-min)/(max-min)*(y1-y0);
  const segment=(a,b,d,e,color,width=1)=>{
    c.strokeStyle=color;c.lineWidth=width;c.beginPath();c.moveTo(a,b);c.lineTo(d,e);c.stroke();
  };
  c.font='11px Arial';c.fillStyle='#a8b7ad';
  for(let i=0;i<=4;i++){
    const t=i/4,height=left+t*(right-left),value=min+t*(max-min),yy=y(value);
    segment(x0,yy,x1,yy,'#35413a');c.textAlign='right';c.fillText(fmt(value,2),x0-5,yy+4);
    c.textAlign=i===0?'left':i===4?'right':'center';c.fillText(fmt(height-zero(),0),x(height),y1+17);
  }
  for(const [name,m] of series) {
    const color=colors[name];
    c.beginPath();c.strokeStyle=color;c.lineWidth=name==='variant'?2.2:2.9;
    if(name==='baseline') c.setLineDash([4,3]);
    m.samples.forEach((q,i)=>i?c.lineTo(x(q.hubZ),y(q[key])):c.moveTo(x(q.hubZ),y(q[key])));c.stroke();
    c.setLineDash([]);
    for(const stop of [m.start,m.end]) {
      const xx=x(stop.hubZ),yy=y(stop[key]);
      segment(xx,yy-4,xx,yy+4,color,2);
    }
    c.setLineDash([3,5]);
    for(const q of m.stable) segment(x(q.hubZ),y0,x(q.hubZ),y1,color);
    if(key==='force') segment(x0,y(m.p.load),x1,y(m.p.load),color,.5);
    c.setLineDash([]);
    const active=SM.atHeight(m,book.height);
    if(active){c.fillStyle=color;c.beginPath();c.arc(x(book.height),y(active[key]),3.5,0,Math.PI*2);c.fill();}
  }
  segment(x(book.height),y0,x(book.height),y1,colors.cursor);
}
function scrubPlot(event,surface) {
  const box=surface.getBoundingClientRect(),[left,right]=chartBounds();
  const fraction=(event.clientX-box.left-55)/(box.width-67);
  setWorkbenchTravel(left+Math.max(0,Math.min(1,fraction))*(right-left)-zero());
}
function setupPlot(title,key) {
  const card=document.createElement('div'),heading=document.createElement('h3'),surface=document.createElement('canvas');
  card.className='plot-card';heading.textContent=title;surface.setAttribute('aria-label',title+' against wheel travel');
  surface.onpointerdown=e=>{surface.setPointerCapture(e.pointerId);scrubPlot(e,surface);};
  surface.onpointermove=e=>{if(surface.hasPointerCapture(e.pointerId))scrubPlot(e,surface);};
  card.append(heading,surface);$('plotsGrid').append(card);book.charts.push({surface,key});
}
function setFields(p) {
  book.input={...p};
  for(const [key] of [...springFields,...geometryFields]) $('model-'+key).value=fmt(book.input[key],key==='rate'?4:2);
  solveVariant();
}
function initializeWorkbench() {
  setupControls('springInputs',springFields);setupControls('geometryInputs',geometryFields);
  for(const [title,key] of plotSpecs) setupPlot(title,key);
  $('travel').oninput=()=>setWorkbenchTravel(Number($('travel').value));
  $('pin').onclick=()=>{if(!book.variant.error){book.baseline=book.variant;syncWorkbench();}};
  $('restore').onclick=()=>{book.baseline=SM.solve(SM.stock);book.height=0;setFields(SM.stock);};
  $('mountExample').onclick=()=>setFields({...book.baseline.p,lowerAlong:book.baseline.p.lowerAlong+10});
  for(const button of document.querySelectorAll('[data-pose]')) button.onclick=()=>{
    const m=book.variant.error?book.baseline:book.variant;
    const q={droop:m.start,bump:m.end,ride:m.ride}[button.dataset.pose];
    if(q) setWorkbenchTravel(q.hubZ-zero());
    else $('workbenchStatus').textContent='This setup has no unique stable ride height under the selected corner load.';
  };
  $('exportSweep').onclick=()=>{
    const header='setup,wheel_height_from_baseline_droop_mm,theta_deg,shock_length_mm,shock_compression_mm,motion_ratio,wheel_force_n,wheel_stiffness_n_per_mm,spring_energy_j';
    const data=setups().flatMap(([name,m])=>(m.samples??[]).map(q=>
      [name,...[q.hubZ-zero(),q.theta/SM.deg,q.ell,q.compression,q.ratio,q.force,q.stiffness,q.energy].map(n=>n.toFixed(6))].join(',')));
    const url=URL.createObjectURL(new Blob([[header,...data].join('\r\n')],{type:'text/csv'}));
    const a=document.createElement('a');a.href=url;a.download='terra-suspension-sweep.csv';a.click();
    setTimeout(()=>URL.revokeObjectURL(url),1000);
  };
  syncWorkbench();
}
function render() {
  pending=0;
  const {clientWidth:width,clientHeight:height}=canvas;
  const dpr=Math.min(devicePixelRatio,2);
  for(const c of [canvas,overlay]) {
    if(c.width!==Math.round(width*dpr)||c.height!==Math.round(height*dpr)) {
      c.width=Math.round(width*dpr);c.height=Math.round(height*dpr);
    }
  }
  const s=states[mode], cy=Math.cos(s.yaw), sy=Math.sin(s.yaw), cp=Math.cos(s.pitch), sp=Math.sin(s.pitch);
  const eye=[cy*cp,sy*cp,sp], right=[-sy,cy,0], up=cross(eye,right);
  const pixels=Math.min(width,height)*.5*s.zoom/s.span, sx=2*pixels/width, syScreen=2*pixels/height, z=.6;
  camera={right,up,eye,center:s.center,pixels,width,height};
  gl.viewport(0,0,canvas.width,canvas.height);
  gl.clearColor(0,0,0,0);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
  ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,width,height);
  gl.uniformMatrix4fv(uniforms.projection,false,new Float32Array([
    right[0]*sx,up[0]*syScreen,-eye[0]*z,0,
    right[1]*sx,up[1]*syScreen,-eye[1]*z,0,
    right[2]*sx,up[2]*syScreen,-eye[2]*z,0,
    -dot(s.center,right)*sx,-dot(s.center,up)*syScreen,dot(s.center,eye)*z,1
  ]));
  gl.uniform4fv(uniforms.clipRect,crop());
  if(mode==='cad') {
    gl.bindVertexArray(meshVao);gl.uniform3fv(uniforms.tint,[.91,.52,.40]);
    gl.drawElements(gl.TRIANGLES,faces.length,gl.UNSIGNED_INT,0);
    for(const [id,[name,p]] of Object.entries(bearings)) {
      if(!$('corner').value||$('corner').value===id) mark(p,id.toUpperCase()+' bearing','#c9f58e');
    }
    for(const {point,name} of marks) if(inCrop(point)) mark(point,name,'#83e1f3');
    if(currentPick&&inCrop(currentPick)) mark(currentPick,'Selected','#fbe08a',10,12);
  } else {
    renderWorkbench();
  }
  const origin=[42,height-39];
  for(const [label,axis,color] of [['X',[1,0,0],'#f39380'],['Y',[0,1,0],'#bce68b'],['Z',[0,0,1],'#80d5f2']]) {
    const x=origin[0]+dot(axis,right)*23,y=origin[1]-dot(axis,up)*23;
    ctx.strokeStyle=color;ctx.lineWidth=1.5;ctx.beginPath();ctx.moveTo(...origin);ctx.lineTo(x,y);ctx.stroke();
    if(Math.hypot(x-origin[0],y-origin[1])>2) {ctx.fillStyle=color;ctx.font='12px Arial';ctx.fillText(label,x+3,y-4);}
  }
}
function schedule(){if(!pending) pending=requestAnimationFrame(render);}
function inCrop(p) {const c=crop();return p[0]>=c[0]&&p[0]<=c[1]&&p[1]>=c[2]&&p[1]<=c[3];}
function pick(x,y) {
  const {right,up,eye,center,pixels,width,height}=camera;
  const origin=add(center,add(mul(right,(x-width*.5)/pixels),mul(up,(height*.5-y)/pixels)));
  const screen=new Float64Array(positions.length);
  for(let i=0;i<positions.length;i+=3) {
    const px=positions[i],py=positions[i+1],pz=positions[i+2];
    const dx=px-origin[0],dy=py-origin[1],dz=pz-origin[2];
    screen[i]=dx*right[0]+dy*right[1]+dz*right[2];
    screen[i+1]=dx*up[0]+dy*up[1]+dz*up[2];
    screen[i+2]=dx*eye[0]+dy*eye[1]+dz*eye[2];
  }
  let best=-Infinity, result=null;
  for(let i=0;i<faces.length;i+=3) {
    const a=3*faces[i],b=3*faces[i+1],c=3*faces[i+2];
    const ax=screen[a],ay=screen[a+1],bx=screen[b],by=screen[b+1],cx=screen[c],cy=screen[c+1];
    if(Math.min(ax,bx,cx)>0||Math.max(ax,bx,cx)<0||Math.min(ay,by,cy)>0||Math.max(ay,by,cy)<0) continue;
    const determinant=(by-cy)*(ax-cx)+(cx-bx)*(ay-cy);
    if(Math.abs(determinant)<1e-15) continue;
    const u=((by-cy)*-cx+(cx-bx)*-cy)/determinant;
    const v=((cy-ay)*-cx+(ax-cx)*-cy)/determinant, w=1-u-v;
    if(u<0||v<0||w<0) continue;
    const depth=u*screen[a+2]+v*screen[b+2]+w*screen[c+2];
    if(depth<=best) continue;
    const p=add(origin,mul(eye,depth));
    if(inCrop(p)){best=depth;result=p;}
  }
  currentPick=result;
  updatePoints();schedule();
}
function updatePoints() {
  $('picked').textContent=currentPick ? mm(currentPick)+' mm'+(marks.length ? ' · '+(norm(sub(currentPick,marks.at(-1).point))*1000).toFixed(1)+' mm from last mark' : '') : 'Click a point on the mesh.';
  $('savePoint').disabled=!currentPick;
  $('exportPoints').disabled=$('clearPoints').disabled=!marks.length;
  $('marks').replaceChildren(...marks.map(({name,point})=>{
    const li=document.createElement('li');li.textContent=name+' · '+mm(point)+' mm';return li;
  }));
}
$('savePoint').onclick=()=>{
  if(!currentPick) return;
  marks.push({name:$('pointName').value.trim()||'Point '+(marks.length+1),point:currentPick});
  $('pointName').value='';currentPick=null;updatePoints();schedule();
};
$('clearPoints').onclick=()=>{marks=[];currentPick=null;updatePoints();schedule();};
$('exportPoints').onclick=()=>{
  const csv=['name,x_mm,y_mm,z_mm',...marks.map(({name,point})=>'"'+name.replaceAll('"','""')+'",'+point.map(v=>(v*1000).toFixed(3)).join(','))].join('\r\n');
  const url=URL.createObjectURL(new Blob([csv],{type:'text/csv'}));
  const a=document.createElement('a');a.href=url;a.download='terra-suspension-surface-points.csv';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
};
function changeMode(value) {
  mode=value;
  for(const key of ['cad','linkage']) $(key).setAttribute('aria-pressed',String(mode===key));
  for(const key of ['physical','measurement']) $(key).hidden=mode!=='cad';
  $('analytical').hidden=mode==='cad';
  $('workbenchPlots').hidden=mode==='cad';
  $('hint').textContent='Drag to orbit · Scroll to zoom'+(mode==='cad'?' · Click a surface to measure':' · Drag the wheel marker to sweep travel');
  schedule();
}
function zoom(factor) {
  const s=states[mode];s.zoom=Math.max(.55,Math.min(9,s.zoom*factor));schedule();
}
$('cad').onclick=()=>changeMode('cad');$('linkage').onclick=()=>changeMode('linkage');
for(const b of document.querySelectorAll('[data-preset]')) b.onclick=()=>{
  const k=b.dataset.preset,s=states[mode];
  if(k==='in'||k==='out'){zoom(k==='in'?1.25:.8);return;}
  [s.yaw,s.pitch]=k==='iso'&&mode==='linkage'?[-1.16,.25]:presets[k];
  schedule();
};
$('corner').onchange=()=>{
  const id=$('corner').value,s=states.cad;
  if(id){const [x,y]=bearings[id][1];s.center=[x+(id[0]==='f'?-.115:.115),y+(id[1]==='l'?-.12:.12),.45];s.span=.32;}
  else {s.center=[-.014,-.058,.448];s.span=.72;}
  s.zoom=1;currentPick=null;updatePoints();schedule();
};
$('bearings').innerHTML=Object.values(bearings).map(([label,point])=>'<tr><td>'+label+'</td><td>'+mm(point)+'</td></tr>').join('');
let pointer=null;
canvas.onpointerdown=e=>{
  if(!e.isPrimary||e.button!==0)return;
  const rect=canvas.getBoundingClientRect();
  const wheel=mode==='linkage'&&camera ? workbenchWheelMarker() : null;
  const projected=wheel&&project(wheel);
  const wheelDrag=projected&&Math.hypot(e.clientX-rect.left-projected[0],e.clientY-rect.top-projected[1])<22;
  pointer={x:e.clientX,y:e.clientY,startX:e.clientX,startY:e.clientY,moved:false,wheelDrag,travel:Number($('travel').value)};
  canvas.setPointerCapture(e.pointerId);
};
canvas.onpointermove=e=>{
  if(!pointer)return;
  if(!pointer.moved&&Math.hypot(e.clientX-pointer.startX,e.clientY-pointer.startY)<4)return;
  pointer.moved=true;
  if(pointer.wheelDrag) {
    const verticalPixels=camera.pixels*Math.max(.25,Math.abs(camera.up[2]));
    setWorkbenchTravel(pointer.travel+(pointer.startY-e.clientY)*1000/verticalPixels);
    return;
  }
  const s=states[mode];s.yaw-=(e.clientX-pointer.x)*.009;
  s.pitch=Math.max(-Math.PI/2,Math.min(Math.PI/2,s.pitch+(e.clientY-pointer.y)*.009));
  pointer.x=e.clientX;pointer.y=e.clientY;schedule();
};
canvas.onpointerup=e=>{
  if(pointer&&!pointer.moved&&mode==='cad'&&camera) {
    const rect=canvas.getBoundingClientRect();pick(e.clientX-rect.left,e.clientY-rect.top);
  }
  pointer=null;
};
canvas.onpointercancel=()=>{pointer=null;};
canvas.addEventListener('wheel',e=>{e.preventDefault();zoom(Math.exp(-e.deltaY*.001));},{passive:false});
new ResizeObserver(schedule).observe(canvas);
initializeWorkbench();
changeMode('linkage');
