// Fit actual offsets, gains AND phase errors using externally measured mechanical angles.
// node tools/fit_reference.mjs reference.csv calibration_fitted.h [magnet_pole_pairs]
// CSV header: angle_deg,adc1,adc2,adc3. Collect a full mechanical turn, >=36 points.
import fs from 'node:fs';
const [input,output,pairText='1']=process.argv.slice(2);
const pairs=Number(pairText);
if(!input||!output||!Number.isInteger(pairs)||pairs<1||pairs>65535)
  throw Error('Usage: node fit_reference.mjs input.csv output.h [magnet_pole_pairs]');
const lines=fs.readFileSync(input,'utf8').replace(/^\uFEFF/,'').trim().split(/\r?\n/);
if(lines.shift().trim()!=='angle_deg,adc1,adc2,adc3') throw Error('Unexpected CSV header');
const rows=lines.filter(x=>x.trim()).map(x=>x.split(',').map(Number));
if(rows.length<36||rows.some(r=>r.length!==4||r.some(v=>!Number.isFinite(v))||r.slice(1).some(v=>v<=8||v>=4087)))
  throw Error('Need >=36 finite, unclipped samples');
const occupied=new Set(rows.map(r=>Math.floor(((r[0]*pairs%360+360)%360)/15)));
if(occupied.size<20) throw Error('Insufficient magnetic phase coverage (need >=20 of 24 bins)');
const gram=Array.from({length:3},()=>[0,0,0]);
const rhs=Array.from({length:3},()=>[0,0,0]);
for(const row of rows){
  const t=row[0]*pairs*Math.PI/180, f=[1,Math.cos(t),Math.sin(t)];
  for(let i=0;i<3;i++) for(let j=0;j<3;j++) { gram[i][j]+=f[i]*f[j]; rhs[i][j]+=f[i]*row[j+1]; }
}
const a=gram.map((r,i)=>[...r,...rhs[i]]);
for(let k=0;k<3;k++){
  let p=k;
  for(let i=k+1;i<3;i++) if(Math.abs(a[i][k])>Math.abs(a[p][k])) p=i;
  [a[k],a[p]]=[a[p],a[k]];
  if(Math.abs(a[k][k])<1e-8*rows.length) throw Error('Singular reference data');
  const d=a[k][k]; for(let j=k;j<6;j++) a[k][j]/=d;
  for(let i=0;i<3;i++) if(i!==k){const f=a[i][k];for(let j=k;j<6;j++)a[i][j]-=f*a[k][j];}
}
const offset=a[0].slice(3), cosine=a[1].slice(3), sine=a[2].slice(3);
const rms=[0,0,0];
for(const r of rows){
  const t=r[0]*pairs*Math.PI/180;
  for(let i=0;i<3;i++) rms[i]+=(r[i+1]-offset[i]-cosine[i]*Math.cos(t)-sine[i]*Math.sin(t))**2;
}
const amp=cosine.map((v,i)=>Math.hypot(v,sine[i]));
let cc=0,ss=0,cs=0;
for(let i=0;i<3;i++){cc+=cosine[i]**2;ss+=sine[i]**2;cs+=cosine[i]*sine[i];}
if(amp.some(v=>v<64)||cc*ss-cs*cs<=0.001*(cc+ss)**2) throw Error('Weak or collinear magnetic signals');
const errors=rms.map((v,i)=>Math.sqrt(v/rows.length)/amp[i]);
if(errors.some(v=>v>0.05)) throw Error('Sinusoidal model residual >5%; inspect magnet/geometry/clipping or use reference LUT calibration');
const f=x=>`${x.toFixed(7)}f`;
let body='/* Generated from external reference angles. Validate on a separate revolution. */\n#ifndef CALIBRATION_FITTED_H\n#define CALIBRATION_FITTED_H\n#include "hall3_encoder.h"\nstatic inline void hall3_load_reference_cal(hall3_config_t *c)\n{\n    hall3_default_config(c);\n';
for(let i=0;i<3;i++) body+=`    c->offset[${i}]=${f(offset[i])}; c->cosine[${i}]=${f(cosine[i])}; c->sine[${i}]=${f(sine[i])};\n`;
body+=`    c->magnet_pole_pairs=${pairs};\n    c->calibrated=true;\n}\n#endif\n`;
fs.writeFileSync(output,body);
console.log(JSON.stringify({samples:rows.length,magneticPhaseBins:occupied.size,offset,cosine,sine,relativeRms:errors},null,2));
