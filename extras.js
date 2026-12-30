// Landmarks, street detail, weather, sound, mission path, panels and big map.
export function createExtras(c){
const {THREE,scene,camera,mapShapes}=c;
const V=THREE.Vector3, o=new THREE.Object3D(), $=id=>document.getElementById(id);
const post=(url,obj)=>fetch(url,{method:'POST',headers:{'X-Sim':'1'},body:JSON.stringify(obj)});
let seed=99; const rnd=()=>(seed=(seed*16807)%2147483647)/2147483647;

document.head.insertAdjacentHTML('beforeend',`<style>
#flag{left:14px;top:262px;min-width:190px;max-width:260px}#flag b{color:#ffd76a}
#warn{position:fixed;left:50%;top:52px;transform:translateX(-50%);background:rgba(170,30,20,.88);padding:6px 16px;border-radius:8px;font-weight:700}
#warn:empty{display:none}
#big{position:fixed;z-index:5;left:8vw;top:6vh;width:84vw;height:88vh;background:rgba(6,11,20,.95);border:1px solid #3a5580;border-radius:12px;display:none;cursor:zoom-in}
#osd{position:fixed;inset:0;pointer-events:none;display:none}
#osd i{position:absolute;left:50%;top:50%;width:44px;height:44px;margin:-23px;border:1px solid rgba(255,255,255,.8);border-radius:50%}
#osd i:after,#osd i:before{content:'';position:absolute;background:#fff}#osd i:after{left:21px;top:-14px;width:1px;height:72px;opacity:.5}
#osd i:before{top:21px;left:-14px;height:1px;width:72px;opacity:.5}
#osd span{position:absolute;left:50%;top:calc(50% + 52px);transform:translateX(-50%);font:12px Consolas,monospace;text-shadow:0 0 3px #000;white-space:nowrap}
.cine #warn{display:none}
</style>`);
document.body.insertAdjacentHTML('beforeend','<div class="p" id="flag"></div><div id="warn"></div><canvas id="big"></canvas><div id="osd"><i></i><span></span></div>');

// ---------- city detail ----------
function instanced(geo,mat,spots){
  if(!spots.length)return null; const m=new THREE.InstancedMesh(geo,mat,spots.length);
  spots.forEach((s,i)=>{o.position.set(s[0],s[1],-s[2]);o.rotation.set(0,s[3]||0,0);o.scale.set(1,1,1);o.updateMatrix();m.setMatrixAt(i,o.matrix)});
  scene.add(m); return m;
}
const lines=new THREE.MeshBasicMaterial({color:0xd9d4b8,side:THREE.DoubleSide});
const lampMat=new THREE.MeshBasicMaterial({color:0x6b6b66});
function label(text,x,y,z){
  const cv=document.createElement('canvas'),g=cv.getContext('2d'); g.font='600 34px system-ui,sans-serif';
  cv.width=Math.ceil(g.measureText(text).width)+32; cv.height=52;
  g.fillStyle='rgba(8,14,24,.78)';g.fillRect(0,0,cv.width,52);g.fillStyle='#fff';g.font='600 34px system-ui,sans-serif';g.textBaseline='middle';g.fillText(text,16,28);
  const t=new THREE.CanvasTexture(cv);t.colorSpace=THREE.SRGBColorSpace;
  const s=new THREE.Sprite(new THREE.SpriteMaterial({map:t,sizeAttenuation:false,depthWrite:false}));
  s.scale.set(cv.width/52*.028,.028,1); s.position.set(x,y,-z); scene.add(s);
}
function city(data){
  // lane markings and streetlights
  const p=[],poles=[],heads=[];
  for(const r of data.roads){ if(r.w<9)continue; let run=0,next=15;
    for(let i=1;i<r.pts.length;i++){const a=r.pts[i-1],b=r.pts[i],dx=b[0]-a[0],dy=b[1]-a[1],L=Math.hypot(dx,dy);if(L<.1)continue;
      const ux=dx/L,uy=dy/L,y=.2+r.w*.004;
      for(let s=(12-run%12)%12;s+4<L&&p.length<90000;s+=12){
        const q=[[s,.18],[s,-.18],[s+4,-.18],[s+4,.18]].map(([t,w])=>[a[0]+ux*t-uy*w,a[1]+uy*t+ux*w]);
        for(const k of [0,1,2,0,2,3])p.push(q[k][0],y,-q[k][1])}
      for(;next<run+L&&poles.length<500;next+=45){const t=next-run,x=a[0]+ux*t-uy*(r.w/2+1),z=a[1]+uy*t+ux*(r.w/2+1);
        if(Math.hypot(x,z)<25)continue; poles.push([x,4,z]);heads.push([x+uy*.8,8,z-ux*.8])}
      run+=L}}
  if(p.length){const g=new THREE.BufferGeometry();g.setAttribute('position',new THREE.Float32BufferAttribute(p,3));scene.add(new THREE.Mesh(g,lines))}
  instanced(new THREE.CylinderGeometry(.09,.14,8,5),new THREE.MeshStandardMaterial({color:0x54585e,roughness:.6,metalness:.6}),poles);
  instanced(new THREE.BoxGeometry(.9,.22,.4),lampMat,heads);
  // water tanks and stair rooms on low roofs
  const tanks=[],rooms=[];
  for(const b of data.buildings){ if(b.h>30||tanks.length>=500)continue;
    const x=b.pts.reduce((s,q)=>s+q[0],0)/b.pts.length,y=b.pts.reduce((s,q)=>s+q[1],0)/b.pts.length;
    const k=.35+rnd()*.25, q=b.pts[0];
    tanks.push([x+(q[0]-x)*k,b.h+1,y+(q[1]-y)*k]); if(rnd()<.6)rooms.push([x-(q[0]-x)*.3,b.h+1.3,y-(q[1]-y)*.3,rnd()*3])}
  instanced(new THREE.CylinderGeometry(1.1,1.1,2,10),new THREE.MeshStandardMaterial({color:0x2a2c30,roughness:.7}),tanks);
  instanced(new THREE.BoxGeometry(3.4,2.6,3),new THREE.MeshStandardMaterial({color:0xcabfae,roughness:.9}),rooms);
  // named places from the map; Cyber Towers gets its own crown
  const seen=new Set();
  const named=data.buildings.filter(b=>b.name).sort((a,b)=>/cyber towers/i.test(b.name)-/cyber towers/i.test(a.name)||b.h-a.h);
  for(const b of named){ if(seen.size>=14)break; if(seen.has(b.name))continue; seen.add(b.name);
    const x=b.pts.reduce((s,q)=>s+q[0],0)/b.pts.length,y=b.pts.reduce((s,q)=>s+q[1],0)/b.pts.length;
    label(b.name,x,b.h+12,y);
    if(/cyber towers/i.test(b.name)){
      const rad=Math.max(8,Math.min(...b.pts.map(q=>Math.hypot(q[0]-x,q[1]-y)))*.8);
      const metal=new THREE.MeshStandardMaterial({color:0xd5dbe2,roughness:.25,metalness:.85});
      for(const [r2,h] of [[rad,3],[rad*.6,9]]){const ring=new THREE.Mesh(new THREE.TorusGeometry(r2,.6,8,48),metal);ring.rotation.x=Math.PI/2;ring.position.set(x,b.h+h,-y);scene.add(ring)}
      const mast=new THREE.Mesh(new THREE.CylinderGeometry(.3,.7,14,8),metal);mast.position.set(x,b.h+7,-y);scene.add(mast)}}
}

let note='',noteAt=0; function flash(t){note=t;noteAt=performance.now()}

// ---------- mission path ----------
const path=new THREE.Line(new THREE.BufferGeometry(),new THREE.LineDashedMaterial({color:0xffd23f,dashSize:6,gapSize:4}));
path.frustumCulled=false;scene.add(path);
// waypoints are small dots with a fixed size on screen, however close the camera is
const DOT=4;                                    // waypoint dot size in pixels
const dotImg=document.createElement('canvas');dotImg.width=dotImg.height=32;
{const g=dotImg.getContext('2d');g.fillStyle='#fff';g.beginPath();g.arc(16,16,15,0,7);g.fill()}
const marks=new THREE.Points(new THREE.BufferGeometry(),new THREE.PointsMaterial({size:DOT,sizeAttenuation:false,vertexColors:true,map:new THREE.CanvasTexture(dotImg),alphaTest:.5}));
marks.frustumCulled=false;scene.add(marks); let pathKey='';
const cDone=new THREE.Color(0x48e08a),cNext=new THREE.Color(0xff8a2a),cTodo=new THREE.Color(0xffd23f);
function mission(S){
  const k=JSON.stringify([S.mission,S.wp]);
  if(k===pathKey)return; pathKey=k;
  const pts=(S.mission||[]).map(([n,e,u])=>new V(e,u+.5,-n));
  path.geometry.dispose();path.geometry=new THREE.BufferGeometry().setFromPoints(pts);path.computeLineDistances();
  const col=[];pts.forEach((q,i)=>{const c=i<S.wp?cDone:i===S.wp?cNext:cTodo;col.push(c.r,c.g,c.b)});
  marks.geometry.dispose();marks.geometry=new THREE.BufferGeometry().setFromPoints(pts);
  marks.geometry.setAttribute('color',new THREE.Float32BufferAttribute(col,3));
}

// ---------- weather and wind ----------
const WEATHER=['Clear','Haze','Rain'], WIND=[0,4,8]; let weather=0, wind=0;
const DROPS=900, drops=new Float32Array(DROPS*6), seeds=Array.from({length:DROPS},()=>[rnd()*60-30,rnd()*40,rnd()*60-30]);
const rain=new THREE.LineSegments(new THREE.BufferGeometry(),new THREE.LineBasicMaterial({color:0xbfd4ee,transparent:true,opacity:.45}));
rain.geometry.setAttribute('position',new THREE.BufferAttribute(drops,3));rain.frustumCulled=false;rain.visible=false;scene.add(rain);

// ---------- sound ----------
let audio=null,muted=true,oscs=[],gain,filter;
function sound(){
  muted=!muted;
  if(!audio){audio=new AudioContext();gain=audio.createGain();gain.gain.value=0;filter=audio.createBiquadFilter();filter.type='lowpass';filter.frequency.value=900;
    filter.connect(gain);gain.connect(audio.destination);
    oscs=[1,1.012,1.991,2.017].map(m=>{const s=audio.createOscillator();s.type='sawtooth';s.connect(filter);s.start();return[s,m]})}
  audio.resume(); flash(muted?'Sound off':'Sound on');
}

// ---------- big map ----------
const big=$('big'); let bigOn=false,zoom=.45;
big.onwheel=e=>{zoom=Math.max(.15,Math.min(4,zoom*(e.deltaY>0?.85:1.18)));drawBig()};
function drawBig(){
  const S=c.state(); if(!bigOn||!S)return;
  const W=big.width=big.clientWidth,H=big.height=big.clientHeight,g=big.getContext('2d');
  const X=e=>W/2+(e-S.e)*zoom,Y=n=>H/2-(n-S.n)*zoom;
  const line=(pts,close)=>{g.beginPath();pts.forEach((q,i)=>g[i?'lineTo':'moveTo'](X(q[0]),Y(q[1])));close&&g.closePath()};
  g.fillStyle='#2b6f8a';mapShapes.water.forEach(w=>{line(w,1);g.fill()});
  g.strokeStyle='#7c869a';mapShapes.roads.forEach(r=>{g.lineWidth=Math.max(1,r.w*zoom*.6);line(r.pts);g.stroke()});
  g.fillStyle='#4a5b80';mapShapes.buildings.forEach(b=>{line(b.pts,1);g.fill()});
  g.fillStyle='#dfe8ff';g.font='12px system-ui,sans-serif';
  if(zoom>.35)mapShapes.buildings.forEach(b=>{if(b.name)g.fillText(b.name,X(b.pts[0][0]),Y(b.pts[0][1]))});
  g.lineWidth=2;g.strokeStyle='#ffd23f';g.setLineDash([8,6]);line((S.mission||[]).map(([n,e])=>[e,n]));g.stroke();g.setLineDash([]);
  (S.mission||[]).forEach(([n,e],i)=>{g.fillStyle=i<S.wp?'#48e08a':'#ffd23f';g.beginPath();g.arc(X(e),Y(n),9,0,7);g.fill();g.fillStyle='#111';g.textAlign='center';g.fillText(i+1,X(e),Y(n)+4);g.textAlign='left'});
  g.strokeStyle='#4fd8ff';line(c.view().trail.map(q=>[q.x,-q.z]));g.stroke();
  g.fillStyle='#48e08a';g.fillRect(X(0)-6,Y(0)-6,12,12);g.fillText('HOME',X(0)+9,Y(0)+4);
  g.save();g.translate(X(S.e),Y(S.n));g.rotate(S.yaw);g.fillStyle='#4fd8ff';g.beginPath();g.moveTo(0,-13);g.lineTo(9,10);g.lineTo(-9,10);g.fill();g.restore();
  g.fillStyle='#dfe8ff';g.fillText('M = close   wheel = zoom   N is up   © OpenStreetMap contributors',14,H-14);
}

// ---------- panels ----------
const MEAN={'0':'Waiting','1':'Load waypoints','2':'Take off / go','3':'Rotate','4':'Hover','5':'Load reroute','6':'Fly reroute','7':'Load jamming route','9':'Abort'};
const esc=t=>String(t).replace(/[&<>]/g,ch=>({'&':'&amp;','<':'&lt;','>':'&gt;'}[ch]));
function hud(){
  const S=c.state(); if(!S)return; const v=c.view(), sc=S.script||{}, total=(S.mission||[]).length;
  $('flag').style.top=($('tel').offsetHeight+24)+'px';
  $('flag').innerHTML=`<div id="title">MISSION</div>Flag <b>${esc(S.flag||'-')}</b> · ${MEAN[S.flag]||'Unknown'}<br>
    Script: ${sc.alive?esc(sc.state):'not running'}<br>File: ${sc.alive&&sc.file?esc(sc.file):'-'}<br>
    Waypoints: ${total?Math.min(total,S.wp)+' / '+total+' reached':'none'}<br>
    ${total?`<progress value="${Math.min(total,S.wp)}" max="${total}" style="width:100%"></progress>`:''}
    Wind: ${Math.hypot(...(S.wind||[0,0])).toFixed(0)} m/s · ${WEATHER[weather]}`;
  $('warn').textContent=S.crashed?'CRASHED: press R to reset':S.armed&&S.battery<25?'LOW BATTERY '+S.battery.toFixed(0)+' %':
    performance.now()-noteAt<5000?note:'';
  $('osd').style.display=v.mode===2?'block':'none';
  if(v.mode===2)$('osd').lastElementChild.textContent=`PAN ${(v.pan*57.3).toFixed(0)}°  TILT ${(v.tilt*57.3).toFixed(0)}°  ALT ${S.u.toFixed(0)} m`;
  mission(S); drawBig();
}
function key_(k){
  if(k==='m'){bigOn=!bigOn;big.style.display=bigOn?'block':'none';drawBig()}
  if(k==='n')sound();
  if(k==='v')weather=(weather+1)%3;
  if(k==='b'){wind=(wind+1)%3;post('/wind',{speed:WIND[wind],from:270})}   // from the west
}
function frame(dt){
  const S=c.state(), v=c.view();
  // the time-of-day buttons set the fog colour; haze and rain only thicken it
  scene.fog.density=[.00075,.0032,.0022][weather];
  lampMat.color.set(v.night?0xffe2a8:0x6b6b66);
  rain.visible=weather===2;
  if(rain.visible){
    const wn=S?S.wind[0]:0,we=S?S.wind[1]:0, p=camera.position;
    seeds.forEach((s,i)=>{s[1]-=22*dt;s[0]+=we*dt;s[2]-=wn*dt;if(s[1]<0)s[1]+=40;
      if(s[0]>30)s[0]-=60;if(s[0]<-30)s[0]+=60;if(s[2]>30)s[2]-=60;if(s[2]<-30)s[2]+=60;
      const x=p.x+s[0],y=p.y-20+s[1],z=p.z+s[2];drops.set([x,y,z,x-we*.04,y+.9,z+wn*.04],i*6)});
    rain.geometry.attributes.position.needsUpdate=true}
  if(audio){const near=Math.min(1,4/Math.max(1,camera.position.distanceTo(v.pos)));
    gain.gain.setTargetAtTime(muted?0:Math.min(1,v.spin/90)*.09*near,audio.currentTime,.1);
    oscs.forEach(([s,m])=>s.frequency.setTargetAtTime((45+v.spin*1.5)*m,audio.currentTime,.08))}
}
return {city,hud,key:key_,frame};
}
