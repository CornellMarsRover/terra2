// Reduced-order browser preview using the standalone 0596 model's provisional
// ActuatorConfig/CurrentConfig. These values are not hardware limits or calibration.
const COUNT=6, STEP=1/240, ENCODER_PERIOD=1/60, ENCODER_DELAY=.025;
const OUTPUT_STEP=2*Math.PI/8192; // effective single-turn MA600 resolution
const RATIOS=[100,48,64,39,39,36], KT=[4,8.8123,48/7,3.4616,3.4616,3.979];
const RESISTANCE=[.5,.28,.25,.30,.30,.40], LIMIT=[10,12,12,10,10,8];
const INERTIA=[.25,.65,.24,.025,.035,.008], DAMPING=[.7,.9,.6,.2,.2,.1];
const MAX_RATE=[1.2,.85,1,1.8,1.5,2.4], MAX_ACCEL=[5,5,6,8,8,10];
const PLAY=[.10,.55,.12,.16,.16,.12].map(deg=>deg*Math.PI/360);
const STIFFNESS=[800,1800,1400,600,500,450];
const CAPACITY=[90,145,130,75,75,50], COOLING=[3,2,2,3,3,4];
const VOC=24, AMBIENT=25, BUS_OHM=.08;
const clamp=(n,lo,hi)=>Math.min(hi,Math.max(lo,n));
const vector=v=>v?.length===COUNT&&Array.from(v).every(Number.isFinite);
const zeros=()=>Array(COUNT).fill(0);
const quantize=(r,step)=>Math.round(r/step)*step;

export function createArmActuator(initialQ=zeros()) {
  let q,velocity,shaft,shaftVelocity,gear,rawMotorQ,encoderQ,estimateQ;
  let currentA,torqueNm,disturbanceNm,temperatureC,busVolts,time,nextEncoder,delayed;
  function reset(angles) {
    if(!vector(angles))return false;
    q=Array.from(angles);shaft=q.slice();gear=q.slice();
    velocity=zeros();shaftVelocity=zeros();
    rawMotorQ=q.map((angle,j)=>quantize(angle,OUTPUT_STEP/RATIOS[j]));
    encoderQ=q.map(angle=>quantize(angle,OUTPUT_STEP));
    estimateQ=encoderQ.slice();currentA=zeros();torqueNm=zeros();disturbanceNm=zeros();
    temperatureC=Array(COUNT).fill(AMBIENT);busVolts=VOC;
    time=0;nextEncoder=ENCODER_PERIOD;delayed=[];
    return true;
  }
  if(!reset(initialQ))throw new TypeError('Expected six finite initial joint angles');
  function sample() {
    return {q:q.slice(),motorQ:rawMotorQ.slice(),encoderQ:encoderQ.slice(),estimateQ:estimateQ.slice(),
      velocity:velocity.slice(),currentA:currentA.slice(),torqueNm:torqueNm.slice(),
      disturbanceNm:disturbanceNm.slice(),temperatureC:temperatureC.slice(),busVolts,calibrated:false};
  }
  function step({targetQ,dt,loadsNm,bounds,constrainQ,enabled=true,outputFeedback=false}={}) {
    if(!vector(targetQ) || !Number.isFinite(dt) || dt<0)return sample();
    if(!enabled){
      reset(targetQ);
      return sample();
    }
    const envelope=Array.from({length:COUNT},(_,j)=>{
      const b=bounds?.[j];
      return b&&Number.isFinite(b.min)&&Number.isFinite(b.max)&&b.max>=b.min?[b.min,b.max]:[-Infinity,Infinity];
    });
    const loads=vector(loadsNm)?loadsNm:zeros();
    const previous=q.slice(),duration=Math.min(.1,dt),count=Math.ceil(duration/STEP),h=count?duration/count:0;
    for(let n=0;n<count;n++){
      const next=zeros(), expected=zeros();
      let watts=0;
      for(let j=0;j<COUNT;j++){
        const [lo,hi]=envelope[j];
        // Bounded motor-side correction from the observed motor-to-output deflection.
        const correction=outputFeedback?clamp(rawMotorQ[j]-estimateQ[j],-.045,.045):0;
        const setpoint=clamp(targetQ[j]+correction,lo,hi);
        const wantRate=clamp(22*(setpoint-shaft[j]),-MAX_RATE[j],MAX_RATE[j]);
        const wantAccel=clamp(25*(wantRate-shaftVelocity[j]),-MAX_ACCEL[j],MAX_ACCEL[j]);
        const external=clamp(loads[j],-250,250);
        const drag=DAMPING[j]*shaftVelocity[j];
        expected[j]=INERTIA[j]*wantAccel+drag;
        const thermal=clamp((100-temperatureC[j])/25,0,1);
        const backEmf=KT[j]*Math.abs(shaftVelocity[j])/.8;
        const voltageLimit=Math.max(0,(.9*busVolts-backEmf)/RESISTANCE[j]);
        const currentLimit=Math.min(LIMIT[j]*thermal,voltageLimit);
        const demand=clamp((expected[j]+external)/KT[j],-currentLimit,currentLimit);
        currentA[j]+=(-Math.expm1(-h/.004))*(demand-currentA[j]);
        const previousTorque=torqueNm[j];
        torqueNm[j]=KT[j]*currentA[j];
        const accel=clamp((torqueNm[j]-external-drag)/INERTIA[j],-MAX_ACCEL[j],MAX_ACCEL[j]);
        shaftVelocity[j]=clamp(shaftVelocity[j]+h*accel,-MAX_RATE[j],MAX_RATE[j]);
        const rawShaft=shaft[j]+h*shaftVelocity[j];
        shaft[j]=clamp(rawShaft,lo,hi);
        if(shaft[j]!==rawShaft)shaftVelocity[j]=0;
        gear[j]=clamp(gear[j],shaft[j]-PLAY[j],shaft[j]+PLAY[j]);
        const compliant=gear[j]-clamp(external/STIFFNESS[j],-.035,.035);
        next[j]=clamp(q[j]+clamp(compliant-q[j],-MAX_RATE[j]*h,MAX_RATE[j]*h),lo,hi);
        const sensor=quantize(shaft[j],OUTPUT_STEP/RATIOS[j]);
        const torqueChange=clamp(torqueNm[j]-previousTorque,-5,5);
        estimateQ[j]+=sensor-rawMotorQ[j]-torqueChange/STIFFNESS[j];
        rawMotorQ[j]=sensor;
        const copper=currentA[j]**2*RESISTANCE[j];
        watts+=copper+Math.max(0,torqueNm[j]*shaftVelocity[j])/.8;
        temperatureC[j]+=h*(copper-(temperatureC[j]-AMBIENT)/COOLING[j])/CAPACITY[j];
        disturbanceNm[j]+=(-Math.expm1(-h/.035))*(torqueNm[j]-expected[j]-disturbanceNm[j]);
      }
      for(let j=0;j<COUNT;j++){
        velocity[j]=(next[j]-q[j])/h;
        q[j]=next[j];
      }
      busVolts=clamp(VOC-BUS_OHM*watts/Math.max(14,busVolts),14,VOC);
      time+=h;
      if(time+1e-9>=nextEncoder){
        delayed.push({stamp:nextEncoder,output:q.map(x=>quantize(x,OUTPUT_STEP)),predicted:estimateQ.slice()});
        nextEncoder+=ENCODER_PERIOD;
      }
      while(delayed.length&&time+1e-9>=delayed[0].stamp+ENCODER_DELAY){
        const update=delayed.shift();
        for(let j=0;j<COUNT;j++){
          encoderQ[j]=update.output[j];
          // Correct the prediction at the sample time, not against today's moving joint.
          estimateQ[j]+=.25*clamp(encoderQ[j]-update.predicted[j],-.04,.04);
        }
      }
    }
    const limited=constrainQ?.(q.slice(),previous);
    if(vector(limited))return constrain(limited.map((value,j)=>clamp(value,...envelope[j])));
    return sample();
  }
  function constrain(allowedQ) {
    if(!vector(allowedQ))return sample();
    for(let j=0;j<COUNT;j++){
      if(Math.abs(q[j]-allowedQ[j])<1e-8)continue;
      const correction=allowedQ[j]-q[j];
      q[j]=allowedQ[j];gear[j]+=correction;shaft[j]+=correction;
      estimateQ[j]+=correction;
      rawMotorQ[j]=quantize(shaft[j],OUTPUT_STEP/RATIOS[j]);
      shaftVelocity[j]=0;velocity[j]=0;
      for(const observation of delayed){
        observation.output[j]=quantize(q[j],OUTPUT_STEP);
        observation.predicted[j]=estimateQ[j];
      }
    }
    return sample();
  }
  return {reset,step,sample,constrain};
}
