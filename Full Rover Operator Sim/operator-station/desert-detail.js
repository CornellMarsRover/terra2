import * as T from 'three';

const SIZE=64;
function noise(xs,ys,tile) {
  const n=tile.length**.5, ix=Math.floor(xs),iy=Math.floor(ys);
  const smooth=t=>t*t*(3-2*t);
  const u=smooth(xs-ix),v=smooth(ys-iy);
  const a=tile[(iy%n)*n+ix%n],b=tile[(iy%n)*n+(ix+1)%n];
  const c=tile[((iy+1)%n)*n+ix%n],d=tile[((iy+1)%n)*n+(ix+1)%n];
  return T.MathUtils.lerp(T.MathUtils.lerp(a,b,u),T.MathUtils.lerp(c,d,u),v);
}

export function desertDetail(){
  // Precompute two frequencies of wrapped dust mottling. Nothing generates per frame.
  let seed=55805;
  const random=()=>((seed=(Math.imul(1664525,seed)+1013904223)>>>0) / 0x100000000);
  const large=Array.from({length:16},random),small=Array.from({length:256},random);
  const pixels=new Uint8Array(SIZE*SIZE);
  for(let y=0;y<SIZE;y++)for(let x=0;x<SIZE;x++){
    const broad=noise(x/16,y/16,large),grain=noise(x/4,y/4,small);
    pixels[y*SIZE+x]=Math.round(255*(.47*broad+.43*grain+.10*random()));
  }
  const texture=new T.DataTexture(pixels,SIZE,SIZE,T.RedFormat);
  texture.wrapS=texture.wrapT=T.RepeatWrapping;
  texture.minFilter=T.LinearMipmapLinearFilter;
  texture.magFilter=T.LinearFilter;
  texture.generateMipmaps=true;
  texture.needsUpdate=true;
  return texture;
}

export function mdrsGroundMaterial(ortho){
  const detail=desertDetail();
  const material=new T.MeshStandardMaterial({map:ortho,roughness:1});
  // Keep the survey image and slope lighting. Only one extra mipmapped sample.
  material.onBeforeCompile=shader=>{
    shader.uniforms.terraGrain={value:detail};
    shader.vertexShader='varying vec2 vTerraGrain;\n'+shader.vertexShader.replace(
      '#include <begin_vertex>','#include <begin_vertex>\nvTerraGrain=position.xy*0.8;');
    shader.fragmentShader='uniform sampler2D terraGrain;\nvarying vec2 vTerraGrain;\n'+shader.fragmentShader.replace(
      '#include <map_fragment>','#include <map_fragment>\ndiffuseColor.rgb *= 0.87 + 0.26 * texture2D(terraGrain, vTerraGrain).r;');
  };
  return material;
}