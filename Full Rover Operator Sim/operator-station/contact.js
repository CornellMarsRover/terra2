// Short pulses refresh from fresh simulated load; impacts favor the strong motor.
const PULSE_MS = 95;
const REFRESH_MS = 65;

export function validContact(contact) {
  return contact?.valid === true &&
    [contact.force_n,contact.current_a,contact.rumble].every(x=>Number.isFinite(x)&&x>=0) &&
    contact.rumble<=1;
}

export function actuator(pad) {
  const motor=pad?.vibrationActuator??pad?.hapticActuators?.[0];
  return motor&&(typeof motor.playEffect==='function'||typeof motor.pulse==='function')?motor:null;
}

export function supportsRumble(pad) {return Boolean(actuator(pad));}

export function contactRumble() {
  let applied=null,device=null,next=0,current=0,impact=false;
  const ignore=()=>{};
  function stop(){
    const motor=applied;applied=null;device=null;next=0;current=0;impact=false;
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
      const identity=Number.isInteger(pad.index)?pad.index+':'+(pad.id??''):motor;
      if(applied&&device!==identity)stop();
      const hit=sample.kind==='impact';
      if(t<next&&hit===impact&&Math.abs(amount-current)<.10)return;
      applied=motor;device=identity;current=amount;next=t+REFRESH_MS;impact=hit;
      try{
        if(typeof motor.playEffect==='function'){
          Promise.resolve(motor.playEffect('dual-rumble',{
            duration:PULSE_MS,startDelay:0,weakMagnitude:amount*(hit ? .27 : 1),strongMagnitude:amount*(hit ? 1 : .65)
          })).catch(ignore);
        }else Promise.resolve(motor.pulse(amount,PULSE_MS)).catch(ignore);
      }catch{}
    },
  };
}
