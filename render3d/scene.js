import * as THREE from 'three';
import {RoomEnvironment} from 'three/examples/jsm/environments/RoomEnvironment.js';
const D=await (await fetch('data.json')).json();
const F=D.frames, SH=D.shape;
const W=720,H=1280;
const renderer=new THREE.WebGLRenderer({canvas:document.getElementById('c'),antialias:true,preserveDrawingBuffer:true});
renderer.setPixelRatio(1);renderer.setSize(W,H,false);renderer.setClearColor(0x070f1e,1);
renderer.toneMapping=THREE.ACESFilmicToneMapping;renderer.toneMappingExposure=1.0;
renderer.outputColorSpace=THREE.SRGBColorSpace;
const scene=new THREE.Scene();
const pm=new THREE.PMREMGenerator(renderer);scene.environment=pm.fromScene(new RoomEnvironment(),0.04).texture;scene.environmentIntensity=0.55;
// world (x,y,z up) -> three (x,z,-y)
const C=new THREE.Matrix4().set(1,0,0,0, 0,0,1,0, 0,-1,0,0, 0,0,0,1);
const w2t=(x,y,z)=>new THREE.Vector3(x,z,-y);
let seed=7;const rnd=()=>{seed=(seed*16807)%2147483647;return seed/2147483647;};
// ---- sky
{
 const g=new THREE.SphereGeometry(9000,32,16);const col=[];const p=g.attributes.position;
 const top=new THREE.Color('#2f78bd'),hor=new THREE.Color('#d3e6f0'),low=new THREE.Color('#a9b9a0');
 for(let i=0;i<p.count;i++){const y=p.getY(i)/9000;const c=y>0?hor.clone().lerp(top,Math.pow(y,.55)):hor.clone().lerp(low,Math.min(1,-y*4));col.push(c.r,c.g,c.b);}
 g.setAttribute('color',new THREE.Float32BufferAttribute(col,3));
 scene.add(new THREE.Mesh(g,new THREE.MeshBasicMaterial({vertexColors:true,side:THREE.BackSide,fog:false,toneMapped:false})));
}
scene.fog=new THREE.Fog(0xcadbe4,900,7000);
scene.add(new THREE.HemisphereLight(0xdcecff,0x77806c,1.0));
const sun=new THREE.DirectionalLight(0xfff1dc,2.6);sun.position.set(-300,500,-200);scene.add(sun);
// ---- ground
{
 const cv=document.createElement('canvas');cv.width=cv.height=1024;const g=cv.getContext('2d');
 g.fillStyle='#9aa88b';g.fillRect(0,0,1024,1024);
 for(let i=0;i<900;i++){g.fillStyle=`rgba(${70+rnd()*60|0},${100+rnd()*60|0},${60+rnd()*40|0},.10)`;g.beginPath();g.ellipse(rnd()*1024,rnd()*1024,10+rnd()*60,6+rnd()*30,rnd()*3,0,7);g.fill();}
 const t=new THREE.CanvasTexture(cv);t.wrapS=t.wrapT=THREE.RepeatWrapping;t.repeat.set(30,30);t.colorSpace=THREE.SRGBColorSpace;
 const m=new THREE.Mesh(new THREE.PlaneGeometry(20000,20000),new THREE.MeshStandardMaterial({map:t,roughness:1,metalness:0}));m.rotation.x=-Math.PI/2;scene.add(m);
 const road=new THREE.Mesh(new THREE.PlaneGeometry(16,3000),new THREE.MeshStandardMaterial({color:0x59616a,roughness:.95}));road.rotation.x=-Math.PI/2;road.rotation.z=1.0;road.position.set(-40,0.05,0);scene.add(road);
 const pad=new THREE.Mesh(new THREE.BoxGeometry(60,1.2,50),new THREE.MeshStandardMaterial({color:0x9aa1a6,roughness:.9}));pad.position.set(-14,.6,0);scene.add(pad);
}
// ---- tower + arms
const steel=new THREE.MeshStandardMaterial({color:0x4a6074,roughness:.55,metalness:.6});
const steel2=new THREE.MeshStandardMaterial({color:0x34495b,roughness:.6,metalness:.5});
function bar(a,b,w,mat,parent){const A=w2t(...a),B=w2t(...b);const v=B.clone().sub(A);const len=v.length();const m=new THREE.Mesh(new THREE.BoxGeometry(w,len,w),mat);m.position.copy(A).add(B).multiplyScalar(.5);m.quaternion.setFromUnitVectors(new THREE.Vector3(0,1,0),v.normalize());(parent||scene).add(m);return m;}
const tx=-24,th=146;
for(const x of [tx-5,tx+5])for(const y of [-5,5])bar([x,y,0],[x,y,th],1.3,steel);
for(let z=0;z<143;z+=12){const z2=Math.min(z+12,143);
 for(const y of [-5,5]){bar([tx-5,y,z],[tx+5,y,z2],.5,steel2);bar([tx+5,y,z],[tx-5,y,z2],.5,steel2);}
 for(const x of [tx-5,tx+5]){bar([x,-5,z],[x,5,z2],.45,steel2);bar([x,5,z],[x,-5,z2],.45,steel2);bar([x,-5,z],[x,5,z],.6,steel2);}
}
const armMat=[new THREE.MeshStandardMaterial({color:0x7e9aa0,roughness:.5,metalness:.6}),new THREE.MeshStandardMaterial({color:0xa8cccc,roughness:.4,metalness:.6})];
const arms=[];
for(const side of [-1,1]){const g=new THREE.Group();scene.add(g);const a=bar([tx,side*5,114.5],[8,side*7.7,114.5],2.0,armMat[0],g);const b=bar([tx,side*5,107.5],[8,side*7.7,114.5],.8,steel2,g);arms.push({side,a,b,g});}
// arms are re-built each frame (cheap): remove & recreate
function setArms(closed,latched){for(const o of arms){while(o.g.children.length)o.g.remove(o.g.children[0]);const py=4.7+3*(1-closed);bar([tx,o.side*5,114.5],[8,o.side*py,114.5],2.0,armMat[latched?1:0],o.g);bar([tx,o.side*5,107.5],[8,o.side*py,114.5],.8,steel2,o.g);bar([tx,o.side*5,114.5],[8,o.side*py,114.5],2.2,armMat[latched?1:0],o.g).scale.set(.2,1,.2);}}
// ---- ship
const ship=new THREE.Group();ship.matrixAutoUpdate=false;scene.add(ship);
function tex(w,h,fn){const cv=document.createElement('canvas');cv.width=w;cv.height=h;const g=cv.getContext('2d');fn(g,w,h);const t=new THREE.CanvasTexture(cv);t.colorSpace=THREE.SRGBColorSpace;t.anisotropy=4;return t;}
// profile, sampled every 0.5 m
const prof=SH.profile_z_radius_m;const pts=[];
const rAt=z=>{for(let i=0;i<prof.length-1;i++){if(z<=prof[i+1][0]){const f=(z-prof[i][0])/(prof[i+1][0]-prof[i][0]);return prof[i][1]+(prof[i+1][1]-prof[i][1])*f;}}return 0;};
const NZ=104;for(let i=0;i<=NZ;i++){const z=-26+52*i/NZ;pts.push(new THREE.Vector2(Math.max(rAt(z),0.001),z));}
const hullTex=tex(1024,2048,(g,w,h)=>{
 g.fillStyle='#b4bcc1';g.fillRect(0,0,w,h);
 for(let i=0;i<5000;i++){const v=170+rnd()*50|0;g.fillStyle=`rgba(${v},${v+4},${v+8},.12)`;g.fillRect(rnd()*w,rnd()*h,20+rnd()*60,2+rnd()*6);}
 // belly tiles (u around .25): dark hex-like tile grid
 const u0=.25*w;g.save();
 const grad=g.createLinearGradient(u0-.2*w,0,u0+.2*w,0);grad.addColorStop(0,'rgba(24,28,32,0)');grad.addColorStop(.18,'rgba(24,28,32,.95)');grad.addColorStop(.82,'rgba(24,28,32,.95)');grad.addColorStop(1,'rgba(24,28,32,0)');
 g.fillStyle=grad;g.fillRect(u0-.2*w,0,.4*w,h*(40/52));
 g.strokeStyle='rgba(120,130,138,.55)';g.lineWidth=1.2;
 for(let y=0;y<h*(40/52);y+=17){for(let x=u0-.2*w;x<u0+.2*w;x+=19){g.strokeRect(x+((y/17)%2)*9,y,19,17);}}
 g.restore();
 // weld rings every 3 m (40px/m => 120px) plus heavier every 12 m
 for(let z=0;z<=52;z+=3){const y=h*(z/52);g.fillStyle=(z%12===0)?'rgba(60,70,78,.75)':'rgba(70,80,88,.45)';g.fillRect(0,y-2,w,(z%12===0)?5:3);}
 // vertical panel seams
 for(let k=0;k<24;k++){g.fillStyle='rgba(80,90,98,.28)';g.fillRect(k*w/24,0,2,h);}
});
const hullMat=new THREE.MeshStandardMaterial({map:hullTex,roughness:.42,metalness:.85});
const hullGeo=new THREE.LatheGeometry(pts,96);hullGeo.rotateX(Math.PI/2);
const hull=new THREE.Mesh(hullGeo,hullMat);ship.add(hull);
// heating tint shell (visual, driven by the same display rule as before; NOT a temperature)
const tintTex=tex(256,16,(g,w,h)=>{const gr=g.createLinearGradient(0,0,w,0);gr.addColorStop(0,'rgba(255,255,255,0)');gr.addColorStop(.5,'rgba(255,255,255,1)');gr.addColorStop(1,'rgba(255,255,255,0)');g.fillStyle=gr;g.fillRect(0,0,w,h);});
const tintMat=new THREE.MeshBasicMaterial({color:0xff4a1e,transparent:true,opacity:0,alphaMap:tintTex,depthWrite:false,blending:THREE.AdditiveBlending,toneMapped:false});
const tpts=pts.map(p=>new THREE.Vector2(p.x*1.012+.02,p.y));
const tintGeo=new THREE.LatheGeometry(tpts,48,Math.PI/2-1.15,2.3);tintGeo.rotateX(Math.PI/2);
// tint alpha across phi: LatheGeometry u runs 0..1 over phiLength -> alphaMap u works directly
ship.add(new THREE.Mesh(tintGeo,tintMat));
// aft dome + engines
const dark=new THREE.MeshStandardMaterial({color:0x1d2227,roughness:.5,metalness:.8,side:THREE.DoubleSide});
const dome=new THREE.Mesh(new THREE.CircleGeometry(4.5,48),dark);dome.rotation.y=Math.PI;dome.position.z=-26.01;ship.add(dome);
// engine skirt ring
const skirt=new THREE.Mesh(new THREE.CylinderGeometry(4.6,4.6,.5,64,1,true),new THREE.MeshStandardMaterial({color:0x2a3036,roughness:.6,metalness:.7,side:THREE.DoubleSide}));skirt.rotation.x=Math.PI/2;skirt.position.z=-26.1;ship.add(skirt);
const engPos=[[-1.4,-.9,1.05],[1.4,-.9,1.05],[0,1.4,1.05]];
for(const q of [Math.PI/6+2.1,Math.PI/6+4.2,Math.PI/6])engPos.push([2.9*Math.cos(q),2.9*Math.sin(q),.85]);
const bells=[],flames=[];
const flameTex=tex(8,128,(g,w,h)=>{const gr=g.createLinearGradient(0,0,0,h);gr.addColorStop(0,'rgba(255,255,255,1)');gr.addColorStop(.6,'rgba(255,255,255,.45)');gr.addColorStop(1,'rgba(255,255,255,0)');g.fillStyle=gr;g.fillRect(0,0,w,h);});
engPos.forEach(([x,y,r],k)=>{
 const L=2.6,r0=r*.45;
 const bg=new THREE.CylinderGeometry(r0,r,L,32,1,true);bg.rotateX(Math.PI/2);
 const bell=new THREE.Mesh(bg,new THREE.MeshStandardMaterial({color:0x3a3f45,roughness:.35,metalness:.95,side:THREE.DoubleSide,emissive:0x000000}));
 bell.position.set(x,y,-26-L/2+.1);ship.add(bell);bells.push(bell);
 // throat disc visible inside
 const core=new THREE.Mesh(new THREE.CircleGeometry(r0*1.02,24),new THREE.MeshBasicMaterial({color:0x000000,toneMapped:false}));core.position.set(x,y,-25.6);core.rotation.y=Math.PI;ship.add(core);bell.userData.core=core;
 if(k<3){
  const fg=new THREE.ConeGeometry(r*.95,1,24,1,true);fg.translate(0,.5,0);fg.rotateX(-Math.PI/2);
  const outer=new THREE.Mesh(fg,new THREE.MeshBasicMaterial({color:0xff9a55,transparent:true,opacity:.42,alphaMap:flameTex,depthWrite:false,blending:THREE.AdditiveBlending,side:THREE.DoubleSide,toneMapped:false}));
  const fg2=new THREE.ConeGeometry(r*.5,1,24,1,true);fg2.translate(0,.5,0);fg2.rotateX(-Math.PI/2);
  const inner=new THREE.Mesh(fg2,new THREE.MeshBasicMaterial({color:0xffe8b8,transparent:true,opacity:.6,alphaMap:flameTex,depthWrite:false,blending:THREE.AdditiveBlending,side:THREE.DoubleSide,toneMapped:false}));
  outer.position.set(x,y,-26-L+.2);inner.position.copy(outer.position);ship.add(outer,inner);flames.push([outer,inner]);
 }
});
const tailLight=new THREE.PointLight(0xff9a5a,0,120,1.5);tailLight.position.set(0,0,-34);ship.add(tailLight);
// flaps
const flapMat=new THREE.MeshStandardMaterial({color:0xd7e07a,roughness:.5,metalness:.15});
const flapObjs=[];
// Flaps sit on the lateral sides (body +/-y), hinge line parallel to the hull axis, root inside the hull so the hinge stays attached over the whole rotation.
const hingeMat=new THREE.MeshStandardMaterial({color:0x59636b,roughness:.4,metalness:.9});
for(const fl of SH.flaps){
 const v=fl.vertices;const roots=v.filter(p=>Math.abs(Math.abs(p[0])-4.35)<1e-6);
 const zr=roots.map(p=>p[2]);const zmin=Math.min(...zr),zmax=Math.max(...zr);const zc=(zmin+zmax)/2;
 const sgnWorld=Math.sign(v[0][0]);
 for(const sy of [-1,1]){ if(sgnWorld!==1&&false)continue; }
}
// the data has 4 flaps (2 fore, 2 aft, at x=+-4.35). Display: one fore + one aft flap on each lateral side, mirrored.
const seen=new Set();
for(const fl of SH.flaps){
 const v=fl.vertices;const sg=Math.sign(v[0][0]);const key=fl.kind;
 if(seen.has(key))continue;seen.add(key);
 const roots=v.filter(p=>Math.abs(Math.abs(p[0])-4.35)<1e-6);const zc=roots.reduce((a,p)=>a+p[2],0)/roots.length;
 const shp=new THREE.Shape(v.map(p=>new THREE.Vector2((Math.abs(p[0])-4.35)*1.6+.05,(p[2]-zc)*1.15)));
 for(const sy of [-1,1]){
  const g=new THREE.ExtrudeGeometry(shp,{depth:.4,bevelEnabled:true,bevelSize:.05,bevelThickness:.05,bevelSegments:1});
  g.translate(0,0,-.2);
  const M=new THREE.Matrix4().set(0,0,1,0, sy,0,0,0, 0,1,0,0, 0,0,0,1); // (u,v,t)->(x=t,y=sy*u,z=v)
  g.applyMatrix4(M);
  const m=new THREE.Mesh(g,new THREE.MeshStandardMaterial({color:0xd7e07a,roughness:.5,metalness:.15,side:THREE.DoubleSide}));
  const grp=new THREE.Group();grp.position.set(0,sy*4.35,zc);grp.add(m);
  const len=(Math.max(...v.map(p=>p[2]))-Math.min(...v.map(p=>p[2])))*1.15;
  const pin=new THREE.Mesh(new THREE.CylinderGeometry(.28,.28,len*1.1,14),hingeMat);pin.rotation.x=Math.PI/2;pin.position.set(0,0,0);grp.add(pin);
  ship.add(grp);flapObjs.push({grp,m,kind:fl.kind,sy});
 }
}
// belly air streaks
const streaks=[];const stMat=new THREE.MeshBasicMaterial({color:0x4aa3e8,transparent:true,opacity:.8,toneMapped:false});
for(let j=0;j<16;j++){const m=new THREE.Mesh(new THREE.CylinderGeometry(.09,.09,1,6),stMat);m.visible=false;scene.add(m);streaks.push(m);}
// ---- clouds (sprites) and wind streaks
const puff=tex(256,256,(g,w,h)=>{for(let i=0;i<70;i++){const x=w/2+(rnd()-.5)*110,y=h/2+(rnd()-.5)*70,r=25+rnd()*45;const gr=g.createRadialGradient(x,y,0,x,y,r);gr.addColorStop(0,'rgba(226,234,240,.55)');gr.addColorStop(1,'rgba(236,242,246,0)');g.fillStyle=gr;g.fillRect(0,0,w,h);}});
for(let i=0;i<170;i++){const s=new THREE.Sprite(new THREE.SpriteMaterial({map:puff,transparent:true,opacity:.4+rnd()*.3,depthWrite:false,fog:false,color:new THREE.Color().setHSL(.6,.16,.52+rnd()*.22)}));const z=60+Math.pow(rnd(),1.4)*1900;s.position.copy(w2t(-700+rnd()*1000,-900+rnd()*820,z));const sc=80+rnd()*200;s.scale.set(sc*1.6,sc*.7,1);scene.add(s);}
const wind=new THREE.LineSegments(new THREE.BufferGeometry(),new THREE.LineBasicMaterial({color:0xffffff,transparent:true,opacity:.35,toneMapped:false,fog:false}));
{const pos=[];for(let i=0;i<700;i++){const x=-300+rnd()*500,y=-70+rnd()*180,z=rnd()*1700,l=5+rnd()*9;const a=w2t(x,y,z),b=w2t(x,y,z+l);pos.push(a.x,a.y,a.z,b.x,b.y,b.z);}
 wind.geometry.setAttribute('position',new THREE.Float32BufferAttribute(pos,3));scene.add(wind);}
// exhaust smoke puffs
const smoke=[];const smTex=tex(128,128,(g)=>{const gr=g.createRadialGradient(64,64,0,64,64,64);gr.addColorStop(0,'rgba(245,242,235,.85)');gr.addColorStop(1,'rgba(245,242,235,0)');g.fillStyle=gr;g.fillRect(0,0,128,128);});
for(let i=0;i<26;i++){const s=new THREE.Sprite(new THREE.SpriteMaterial({map:smTex,transparent:true,depthWrite:false,opacity:0}));scene.add(s);smoke.push(s);}
// ---- cameras
const cam=new THREE.PerspectiveCamera(32,W/730,1,20000);
const cam2=new THREE.PerspectiveCamera(26,1,.3,2000);
const cam3=new THREE.OrthographicCamera(-18,18,18,-18,1,1000);
const clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
const $=id=>document.getElementById(id);
const dirW=new THREE.Vector3(.30,-1,.12).normalize();
window.setFrame=(j)=>{
 const f=F[j];const [px,py,pz]=f.pos;const R=f.R;
 const Wm=new THREE.Matrix4().set(R[0],R[1],R[2],px, R[3],R[4],R[5],py, R[6],R[7],R[8],pz, 0,0,0,1);
 ship.matrix.copy(C).multiply(Wm);ship.matrixWorldNeedsUpdate=true;ship.updateMatrixWorld(true);
 // tint level (same display rule as before)
 const ff=clamp((f.tilt-10)/65,0,1);const red=.72*ff*ff*(3-2*ff);tintMat.opacity=red*.5;
 // flaps
 const ffl=window.FORCE_FLAP!==undefined?window.FORCE_FLAP:f.flap;const flapTheta=(40*Math.PI/180)*ffl;let hot=Math.min(1,Math.abs(ffl));
 for(const o of flapObjs){o.grp.rotation.z=-o.sy*flapTheta*(o.kind==='forward'?1:-1);o.m.material.color.setRGB(.84+.1*hot,.88+.02*hot,.48-.2*hot);}
 // engines
 let nOn=0;const tt=f.t;
 f.eng.forEach((p,k)=>{const on=p>5000;if(on)nOn++;const fl=flames[k];const len=7+22*p/2.45e6;const flick=1+.05*Math.sin(tt*49+k*2);
  fl[0].visible=fl[1].visible=on;fl[0].scale.set(1,1,len*flick);fl[1].scale.set(1,1,len*.62*flick);bells[k].material.emissive.setRGB(on?.55:0,on?.18:0,0);bells[k].userData.core.material.color.setRGB(on?1:0,on?.75:0,on?.4:0);});
 tailLight.intensity=f.thrust>5000?clamp(f.thrust/2.5e6,0,1)*2500:0;
 // smoke
 smoke.forEach((s,i)=>{if(f.thrust>5000){const age=(tt*.65+i/smoke.length)%1;const th=f.thrust/1e6;
  const b=new THREE.Vector4(Math.sin(i*2.4)*age*8,Math.cos(i*1.8)*age*6,-32-age*(18+th*12),1);
  const wp=new THREE.Vector3(b.x,b.y,b.z).applyMatrix4(ship.matrix);s.position.copy(wp);const sc=6+age*38;s.scale.set(sc,sc,1);s.material.opacity=(1-age)*.38*Math.min(1,th);}else s.material.opacity=0;});
 // belly streaks
 const vel=f.vel;const sp=Math.hypot(...vel);const q=.5*1.225*Math.exp(-Math.max(pz,0)/8500)*sp*sp;
 const showS=q>1500&&f.thrust<5000;
 streaks.forEach((m,i)=>{m.visible=showS;if(!showS)return;const ph=(tt*.9+i*.37)%1;
  const u=new THREE.Vector3(-vel[0]/sp,-vel[1]/sp,-vel[2]/sp);
  const zz=-22+3.4*i;const lx=((i*7)%5-2)*.7;
  const loc=new THREE.Vector3(5.0,lx,zz).applyMatrix4(new THREE.Matrix4().set(R[0],R[1],R[2],px,R[3],R[4],R[5],py,R[6],R[7],R[8],pz,0,0,0,1));
  const a=loc.add(u.clone().multiplyScalar(ph*10));const b=a.clone().add(u.clone().multiplyScalar(9));
  const A=w2t(a.x,a.y,a.z),B=w2t(b.x,b.y,b.z);const v=B.clone().sub(A);m.scale.set(1,v.length(),1);m.position.copy(A).add(B).multiplyScalar(.5);m.quaternion.setFromUnitVectors(new THREE.Vector3(0,1,0),v.normalize());});
 setArms(f.closed,f.latched);
 // main camera (port of the previous framing rule)
 const zz=clamp((pz-120)/300,0,1);const scale=(6.2+3.0*zz*zz*(3-2*zz))*(1+.12*clamp((pz-150)/250,0,1));
 const tgt=[px*clamp((pz-120)/350,0,1),0,Math.max(65,pz-(6+22*(1-clamp((pz-100)/220,0,1))))];
 const dist=730/scale/2/Math.tan(16*Math.PI/180);
 const T=w2t(...tgt);const es=clamp((pz-600)/500,0,1);const el=.12+1.5*es*es*(3-2*es);const dv=new THREE.Vector3(.30,-1,el).normalize();const d3=w2t(dv.x,dv.y,dv.z);
 cam.position.copy(T).sub(d3.clone().multiplyScalar(dist));cam.up.set(0,1,0);cam.lookAt(T);cam.updateMatrixWorld();
 $('shot').style.display='none';
 renderer.setScissorTest(true);renderer.setViewport(0,350,W,730);renderer.setScissor(0,350,W,730);renderer.render(scene,cam);
 const ins=$('inset');const showIns=f.thrust>5000;ins.style.display=showIns?'block':'none';
 if(showIns){
  const camPos=new THREE.Vector3(8,-6,-60).applyMatrix4(ship.matrix);const look=new THREE.Vector3(0,0,-27.5).applyMatrix4(ship.matrix);
  cam2.aspect=1;cam2.fov=26;cam2.updateProjectionMatrix();cam2.position.copy(camPos);cam2.up.copy(new THREE.Vector3(0,1,0).transformDirection(ship.matrix));cam2.lookAt(look);
  const sv=flames.map(fl=>[fl[0].scale.z,fl[1].scale.z]);flames.forEach(fl=>{fl[0].scale.z*=.2;fl[1].scale.z*=.2;});
  renderer.setViewport(24,380,210,210);renderer.setScissor(24,380,210,210);renderer.render(scene,cam2);
  flames.forEach((fl,i)=>{fl[0].scale.z=sv[i][0];fl[1].scale.z=sv[i][1];});
 }
 const ci=$('cinset');const showC=pz<260;ci.style.display=showC?'block':'none';
 if(showC){cam3.left=-18;cam3.right=18;cam3.top=18;cam3.bottom=-18;cam3.position.set(-4,pz+80,0);cam3.up.set(1,0,0);cam3.lookAt(-4,pz-100,0);cam3.updateProjectionMatrix();
  const old=scene.fog;scene.fog=null;renderer.setViewport(24,876,190,190);renderer.setScissor(24,876,190,190);renderer.render(scene,cam3);scene.fog=old;
  $('cx').textContent='Écart x : '+(px>=0?'+':'')+px.toFixed(1)+' m';}
 renderer.setScissorTest(false);
 // overlays
 $('tm').textContent='Temps du modèle : '+f.t.toFixed(1)+' s';{const wpx=20*scale;const e=$('sc20');e.style.width=wpx+'px';e.style.left=(696-wpx)+'px';}
 const G=(k,txt,v,lo,hi)=>{$('gv_'+k).textContent=txt;const fr=clamp((v-lo)/(hi-lo),0,1);$('gf_'+k).style.width=(fr*184)+'px';$('gk_'+k).style.left=(5+fr*184)+'px';};
 G('alt',pz.toFixed(0)+' m',pz,0,2000);G('vz',f.vz.toFixed(1)+' m/s',f.vz,-150,50);G('tilt',f.tilt.toFixed(1)+' deg',f.tilt,0,100);
 G('thr',(f.thrust/1e6).toFixed(2)+' MN',f.thrust/1e6,0,3);G('eng',f.nen+' / 3',f.nen,0,3);G('prop',(f.prop/1000).toFixed(2)+' t',f.prop/1000,0,20);
 G('flow',f.flow.toFixed(0)+' kg/s',f.flow,0,1000);G('acc',f.acc.toFixed(2)+' g0',f.acc,0,5);G('q',(f.q/1000).toFixed(2)+' kPa',f.q/1000,0,8);
 $('phase').textContent=tt<9?'DESCENTE À PLAT':tt<15?'REDRESSEMENT PROPULSÉ':(f.latched?'CONTACT SIMULÉ':'APPROCHE DES BRAS');
 $('cap').textContent=tt<9?"Chute à plat : l'air freine le Ship":tt<15?'Flip : moteurs et ailerons le redressent':(f.latched?'Contact simulé':'Approche des bras');
};
window.READY=true;
