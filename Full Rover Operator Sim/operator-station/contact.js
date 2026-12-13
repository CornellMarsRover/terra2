// Browser vibration is a fallback to the synthetic feedback published by Gazebo.
const PULSE_MS = 95;
const REFRESH_MS = 65;

export function validContact(contact) {
  return contact?.valid === true &&
    [contact.force_n,contact.current_a,contact.rumble].every(x=>Number.isFinite(x)&&x>=0) &&
    contact.rumble<=1;
}

function actuator(pad) {
  const motor=pad?.vibrationActuator??pad?.hapticActuators?.[0];
  return motor&&(typeof motor.playEffect==='function'||typeof motor.pulse==='function')?motor:null;
}

export function supportsRumble(pad) {return Boolean(actuator(pad));}

export function contactRumble() {
  let applied=null,next=0,current=0;
  const ignore=()=>{};
  function stop(){
    const motor=applied;applied=null;next=0;current=0;
    if(!motor)return;
    try{
      if(typeof motor.reset==='function') Promise.resolve(motor.reset()).catch(ignore);
      else if(typeof motor.pulse==='function') Promise.resolve(motor.pulse(0,0)).catch(ignore);
    }catch{}
  }
  return {
    stop,
    update(t,pad,sample,armed){
      const motor=actuator(pad);
      const amount=armed&&validContact(sample)?sample.rumble:0;
      if(!motor||!amount){stop();return;}
      if(applied&&applied!==motor)stop();
      if(t<next&&Math.abs(amount-current)<.10)return;
      applied=motor;current=amount;next=t+REFRESH_MS;
      try{
        if(typeof motor.playEffect==='function'){
          Promise.resolve(motor.playEffect('dual-rumble',{
            duration:PULSE_MS,startDelay:0,weakMagnitude:amount,strongMagnitude:amount*.65
          })).catch(ignore);
        }else Promise.resolve(motor.pulse(amount,PULSE_MS)).catch(ignore);
      }catch{}
    },
  };
}
