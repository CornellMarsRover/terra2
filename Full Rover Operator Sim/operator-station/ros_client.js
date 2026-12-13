// No ROS mode fall-back to local motion: stale feedback freezes the twin.
export function rosClient(consume) {
  const client = crypto.randomUUID();
  let seq = 0, lastSend = -Infinity, lastGood = -Infinity, busy = false;
  let events = [], cameraBusy = false, cameraIndex = 0, nextCamera = 0;
  const camera = document.createElement('canvas');
  const cameraIds = [0, 2, 4, 6, 8, 10];
  return {
    fresh: t => t - lastGood < 600,
    clear() { events = []; },
    event(event) {
      if (event.kind === 'fk') events = events.filter(x => x.kind !== 'fk' || x.joint !== event.joint);
      if (event.kind==='head'||event.kind==='grip') events=events.filter(x=>x.kind!==event.kind);
      if (events.length < 16) events.push(event);
    },
    async update(t, mode, motion) {
      if (busy || t - lastSend < 45) return;
      busy = true; lastSend = t;
      const pending = mode==='arm'?events:[]; events = [];
      try {
        // A timed-out one-shot is dropped, never replayed.
        const signal = AbortSignal.timeout(700);
        const answer = await fetch('./api/sim/input', {
          method:'POST', headers:{'Content-Type':'application/json'},
          body:JSON.stringify({client,seq:seq++,mode,motion,events:pending}), signal,
        });
        if (!answer.ok) return;
        const response=await fetch('./api/sim/state',{cache:'no-store',signal:AbortSignal.timeout(700)});
        if (!response.ok) return;
        const state=await response.json();
        if (!Array.isArray(state.q)||state.q.length!==6) return;
        consume(state); lastGood=performance.now();
      } catch {
        // The ROS-side watchdog stops held input when updates stop.
      } finally {busy=false;}
    },
    capture(t, draw) {
      if(cameraBusy||t<nextCamera||!this.fresh(t))return;
      nextCamera=t+40; cameraBusy=true;
      const i=cameraIndex++%cameraIds.length;
      try {
        draw(camera,i);
        camera.toBlob(async blob=>{
          try {
            if(blob) await fetch('./api/sim/camera/'+cameraIds[i],{
              method:'POST',headers:{'Content-Type':'image/jpeg','X-Sim-Client':client},
              body:blob,signal:AbortSignal.timeout(200),
            });
          } catch {} finally {cameraBusy=false;}
        }, 'image/jpeg', .72);
      } catch {cameraBusy=false;}
    },
  };
}
