import fs from 'node:fs';
import path from 'node:path';
import {spawnSync} from 'node:child_process';
import {fileURLToPath} from 'node:url';
import assert from 'node:assert/strict';
const dir=process.argv[2];
if(!dir) throw Error('Supply a scratch directory');
fs.mkdirSync(dir,{recursive:true});
const csv=path.join(dir,'reference_test.csv'),out=path.join(dir,'fitted_test.h');
const fit=fileURLToPath(new URL('../tools/fit_reference.mjs',import.meta.url));
let data='angle_deg,adc1,adc2,adc3\n';
for(let deg=0;deg<360;deg+=2){
  const raw=[0,1,2].map(i=>Math.round(1900+i*100+(800+i*70)*Math.cos((deg-(i*117+8))*Math.PI/180)));
  data+=`${deg},${raw.join(',')}\n`;
}
fs.writeFileSync(csv,data);
let r=spawnSync(process.execPath,[fit,csv,out],{encoding:'utf8'});
assert.equal(r.status,0,r.stderr);
let report=JSON.parse(r.stdout);
for(let i=0;i<3;i++){
  assert.ok(Math.abs(report.offset[i]-(1900+i*100))<0.2);
  assert.ok(Math.abs(report.cosine[i]-(800+i*70)*Math.cos((i*117+8)*Math.PI/180))<0.3);
  assert.ok(Math.abs(report.sine[i]-(800+i*70)*Math.sin((i*117+8)*Math.PI/180))<0.3);
}
assert.ok(report.relativeRms.every(x=>x<0.001));
fs.writeFileSync(csv,'angle_deg,adc1,adc2,adc3\n'+Array.from({length:100},()=>`0,2048,2048,2048`).join('\n'));
r=spawnSync(process.execPath,[fit,csv,out],{encoding:'utf8'});
assert.notEqual(r.status,0);
console.log('PASS: reference fit coefficients, quantization residual, insufficient coverage rejection');
