const clamp=(x,lo,hi)=>Math.max(lo,Math.min(hi,x));

// Practice-only pad compliance. Use the same synthetic force-to-current
// scale as Gazebo gripper_load.py; neither model is motor calibration.
export function practiceGripLoad(stopOpeningM,commandGrip){
  if(!Number.isFinite(stopOpeningM))return null;
  const overtravel=stopOpeningM-(.00788+.08*commandGrip);
  const force_n=650*Math.max(0,overtravel-.0005);
  if(force_n<=.05)return null;
  const current_a=Math.min(4,force_n*.01016/(.8*.10));
  return {valid:true,force_n,current_a,rumble:Math.min(1,current_a/3)};
}

export function practiceImpact(){
  let expires=0,sample=null;
  return {
    strike(t,speed){
      if(!Number.isFinite(speed)||speed<=0)return;
      expires=t+125;
      sample={valid:true,force_n:0,current_a:0,rumble:clamp(.20+speed/.17*.75,.20,1),kind:'impact'};
    },
    sample:t=>t<expires?sample:null,
    clear(){expires=0;sample=null;},
  };
}
