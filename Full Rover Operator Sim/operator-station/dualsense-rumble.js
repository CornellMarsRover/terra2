export const DUALSENSE_USB={vendorId:0x054c,productId:0x0ce6};
export const isDualSense=pad=>/054c.*0ce6|dualsense/i.test(pad?.id??'');

// USB report 0x02, compatible vibration only. The layout is documented by
// Linux hid-playstation.c; this leaves the LEDs, audio and triggers alone.
export function dualSenseRumble(device){
  if(device.vendorId!==DUALSENSE_USB.vendorId||device.productId!==DUALSENSE_USB.productId||
     !device.collections.some(c=>c.outputReports?.some(r=>r.reportId===2))){
    throw Error('Connect the DualSense by USB.');
  }
  let timeout, generation=0, pending=Promise.resolve();
  const byte=x=>Math.round(Math.max(0,Math.min(1,x))*255);
  function send(strong,weak,seq){
    const report=new Uint8Array(47);
    report.set([3,0,byte(weak),byte(strong)]);
    const write=pending.then(()=>{
      if(seq===generation&&device.opened)return device.sendReport(2,report);
    });
    pending=write.catch(()=>{});
    return write;
  }
  const reset=()=>{
    clearTimeout(timeout);
    return send(0,0,++generation);
  };
  return {
    reset,
    playEffect(_, {duration,strongMagnitude,weakMagnitude}){
      clearTimeout(timeout);
      const seq=++generation;
      const writing=send(strongMagnitude,weakMagnitude,seq);
      timeout=setTimeout(()=>{void reset().catch(()=>{});},Math.min(duration,500));
      return writing;
    }
  };
}
