// Fast browser-only ground lookup and bounded geometric obstacle stops.
// Gazebo uses the same authored meshes with the physical solver instead.
export const ARM_FRONT = -1;
const CLEARANCE_METRES = .43;
const lerp = (a,b,t) => a+(b-a)*t;

function lowerEdge(axis, value, sign=1){
  let a=0, b=axis.length-1;
  while(b-a>1){
    const m=(a+b)>>1;
    if(sign*value>=sign*axis[m])a=m; else b=m;
  }
  return a;
}

export function previewGround(asset, x, y){
  const [xs,ys]=asset.local_axes_cm;
  const cx=x*100,cy=y*100;
  const c=lowerEdge(xs,cx),r=lowerEdge(ys,cy,-1);
  const u=Math.max(0,Math.min(1,(cx-xs[c])/(xs[c+1]-xs[c])));
  const v=Math.max(0,Math.min(1,(cy-ys[r])/(ys[r+1]-ys[r])));
  const top=asset.local_heights_cm[r],bottom=asset.local_heights_cm[r+1];
  const [a,b,d,e]=[top[c],top[c+1],bottom[c],bottom[c+1]];
  if(asset.local_diagonal[r][c]){
    return (u>=v?lerp(a,b,u)+(e-b)*v:lerp(a,d,v)+(e-d)*u)*.01;
  }
  return (u+v<=1?a+(b-a)*u+(d-a)*v:e+(d-e)*(1-u)+(b-e)*(1-v))*.01;
}

export function movePreview(asset,x,y,dx,dy){
  const [xs,ys]=asset.local_axes_cm;
  const safe=(px,py)=>{
    if(px<xs[0]*.01+CLEARANCE_METRES||px>xs.at(-1)*.01-CLEARANCE_METRES||
       py<ys.at(-1)*.01+CLEARANCE_METRES||py>ys[0]*.01-CLEARANCE_METRES)return false;
    return asset.rocks.every(({xyz,scale,yaw_deg})=>{
      const tx=px-xyz[0],ty=py-xyz[1],angle=yaw_deg*Math.PI/180;
      const c=Math.cos(angle),s=Math.sin(angle);
      // An expanded footprint is deliberately conservative; it does not
      // pretend to reproduce Gazebo traction, overturning, or force feedback.
      const u=(tx*c+ty*s)/(scale[0]+CLEARANCE_METRES);
      const v=(-tx*s+ty*c)/(scale[1]+CLEARANCE_METRES);
      return u*u+v*v>=1;
    });
  };
  const steps=Math.max(1,Math.ceil(Math.hypot(dx,dy)/.05));
  for(let i=0;i<steps;i++){
    const sx=dx/steps,sy=dy/steps;
    if(safe(x+sx,y+sy)){x+=sx;y+=sy;continue;}
    if(safe(x+sx,y))x+=sx;
    if(safe(x,y+sy))y+=sy;
  }
  return [x,y];
}
