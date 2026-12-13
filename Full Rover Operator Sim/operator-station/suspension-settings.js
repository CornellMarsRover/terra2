export function suspensionSettings(form, remote, stopInput) {
  const box=form.closest('details'), fields=form.querySelector('fieldset');
  const status=box.querySelector('output');
  const inputs=[...fields.querySelectorAll('input')];
  let startup=null, busy=false;
  box.hidden=!remote;
  if(!remote)return ()=>false;
  const show=settings=>{
    for(const input of inputs)input.value=String(settings[input.name]*Number(input.dataset.scale));
  };
  form.onfocusin=stopInput;
  box.ontoggle=async()=>{
    if(!box.open||startup||busy)return;
    status.textContent='Reading Gazebo setup…';
    try{
      const reply=await fetch('./api/sim/suspension',{cache:'no-store',signal:AbortSignal.timeout(2000)});
      if(!reply.ok)throw Error('This session has no tunable suspension. Launch the MDRS suspension profile.');
      const data=await reply.json();
      show(data.current);
      startup=data.startup;
      fields.disabled=false;
      status.textContent='Changes apply to all four corners in this session.';
    }catch(error){ status.textContent=error.message; }
  };
  form.onsubmit=async event=>{
    event.preventDefault();
    if(!startup||busy)return;
    stopInput();
    busy=true;
    const setup=event.submitter?.value==='restore'?startup:Object.fromEntries(
      inputs.map(input=>[input.name,input.valueAsNumber/Number(input.dataset.scale)]));
    fields.disabled=true;
    status.textContent='Applying to Gazebo…';
    try{
      const reply=await fetch('./api/sim/suspension',{method:'POST',
        headers:{'Content-Type':'application/json'},body:JSON.stringify(setup),
        signal:AbortSignal.timeout(3500)});
      const data=await reply.json();
      if(!reply.ok)throw Error(data?.error??'Gazebo did not accept the setup.');
      show(data.current);
      status.textContent='Applied in Gazebo. Drive the same obstacle to compare.';
    }catch(error){status.textContent=error.message;}
    finally{busy=false;fields.disabled=false;}
  };
  return ()=>busy||(box.open&&form.contains(document.activeElement)&&document.activeElement.matches('input'));
}