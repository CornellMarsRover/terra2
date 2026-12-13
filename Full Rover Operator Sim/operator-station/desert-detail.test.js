import test from 'node:test';
import assert from 'node:assert/strict';
import * as T from 'three';
import {desertDetail,mdrsGroundMaterial} from './desert-detail.js';

test('subtle ground detail is a deterministic 4 KiB tile with mipmaps',()=>{
  const a=desertDetail(), b=desertDetail();
  assert.deepEqual(a.image.data,b.image.data);
  assert.equal(a.image.data.byteLength,4096);
  assert.equal(a.format,T.RedFormat);
  assert.equal(a.wrapS,T.RepeatWrapping);
  assert.equal(a.wrapT,T.RepeatWrapping);
  assert.equal(a.minFilter,T.LinearMipmapLinearFilter);
  assert.equal(a.generateMipmaps,true);
  const values=a.image.data;
  assert(Math.max(...values)-Math.min(...values)>100);
  const mean=values.reduce((sum,v)=>sum+v,0)/values.length;
  assert(Math.abs(.87+.26*mean/255-1)<.02);
});

test('textured material still uses the existing survey image',()=>{
  const ortho=new T.Texture(), mat=mdrsGroundMaterial(ortho);
  assert.equal(mat.map,ortho);
  const shader={uniforms:{},vertexShader:'#include <begin_vertex>',fragmentShader:'#include <map_fragment>'};
  mat.onBeforeCompile(shader);
  assert(shader.vertexShader.includes('position.xy'));
  assert.equal((shader.fragmentShader.match(/texture2D\(/g)||[]).length,1);
});