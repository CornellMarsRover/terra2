import * as T from 'three';

export const PRACTICE_ARM_BASE_X=-.12;

export function addPracticeRover(scene,ground) {
  const deck=new T.MeshStandardMaterial({color:0x777f7b,roughness:.82});
  const tire=new T.MeshStandardMaterial({color:0x272b2b,roughness:1});
  const trim=new T.MeshStandardMaterial({color:0x454c4c,roughness:.86});
  const box=(size,point,material)=>{
    const m=new T.Mesh(new T.BoxGeometry(...size),material);
    m.position.set(...point);scene.add(m);
  };
  box([.68,.51,.125],[-.27,0,-.065],deck);
  box([.10,.14,.025],[PRACTICE_ARM_BASE_X-.01,0,.002],trim);
  const wheelGeo=new T.CylinderGeometry(.125,.125,.069,12);
  const hubGeo=new T.CylinderGeometry(.057,.057,.073,10);
  for(const x of [-.50,-.035])for(const y of [-.275,.275]){
    box([.045,.052,.22],[x,y*.91,ground+.227],trim);
    for(const [geo,mat] of [[wheelGeo,tire],[hubGeo,deck]]){
      const w=new T.Mesh(geo,mat); w.position.set(x,y,ground+.125);scene.add(w);
    }
  }
  box([.045,.045,.37],[-.46,0,.18],trim);
  box([.095,.10,.055],[-.43,0,.37],deck);
  const groundMesh=new T.Mesh(new T.PlaneGeometry(18,18),new T.MeshStandardMaterial({color:0x756856,roughness:1}));
  groundMesh.position.z=ground;scene.add(groundMesh);
  const grid=new T.GridHelper(4,20,0x8a7a64,0x80735f);
  grid.rotation.x=Math.PI/2;grid.position.z=ground+.001;scene.add(grid);
}
