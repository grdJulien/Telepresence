#pragma once

// Control page served by the server node.
// DEVICE below must match a name in the server's `devices` parameter.

inline constexpr const char *kWebPage = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no">
<title>ROS 2 Robot Control</title>
<style>
:root{--bg:#0f1115;--card:#191c23;--fg:#e8eaf0;--muted:#8b91a1;--accent:#4f8cff;--ok:#3ecf8e;--bad:#ff5c5c}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{margin:0;padding:16px;background:var(--bg);color:var(--fg);font-family:system-ui,sans-serif;user-select:none}
h1{font-size:1.2rem;margin:0 0 4px}.status{color:var(--muted);font-size:.85rem;margin-bottom:14px}
.dot{display:inline-block;width:9px;height:9px;border-radius:50%;background:var(--bad);margin-right:6px}.dot.on{background:var(--ok)}
.card{background:var(--card);border-radius:14px;padding:14px;margin-bottom:12px}
.row{display:flex;align-items:center;gap:8px;margin-bottom:12px}.row:last-child{margin-bottom:0}
.label{width:66px;font-weight:600}select{background:#0f1115;color:var(--fg);border:1px solid #2b3040;border-radius:8px;padding:6px}
.bar{flex:1;height:10px;background:#0f1115;border-radius:5px;position:relative;overflow:hidden}.bar>div{position:absolute;top:0;bottom:0;width:4px;background:var(--accent);left:50%}
.val{width:38px;text-align:right;font-variant-numeric:tabular-nums;color:var(--muted)}
label.inv{font-size:.8rem;color:var(--muted);display:flex;align-items:center;gap:4px}
button{width:100%;padding:14px;border:0;border-radius:12px;font-size:1rem;font-weight:600;background:var(--accent);color:white;margin-bottom:10px;touch-action:none}
button.secondary{background:#2b3040}button.active{background:var(--ok)}
input[type=range]{width:100%}.hint{color:var(--muted);font-size:.8rem;margin-top:6px}
.seg{display:flex;gap:8px;margin-bottom:12px}.seg button{flex:1;margin:0;background:#2b3040;color:var(--muted)}.seg button.on{background:var(--accent);color:white}
.pad{display:grid;grid-template-columns:repeat(3, minmax(60px,76px));grid-auto-rows:70px;gap:8px;justify-content:center;margin:4px 0 12px}
.pad button{height:70px;margin:0;padding:0;font-size:1.6rem;background:#2b3040;color:var(--fg)}
.pad button small{display:block;font-size:.65rem;color:var(--muted)}.pad button.down{background:var(--accent);color:white}.pad button.down small{color:white}
.pen-head{display:flex;justify-content:space-between;align-items:center;gap:8px;margin-bottom:10px}
.pen-title{font-weight:700;font-size:1rem}
.pen-meta{color:var(--muted);font-size:.8rem}
#penCanvas{width:100%;max-width:420px;aspect-ratio:1/1;display:block;margin:0 auto 10px;background:#140f0f;border:1px solid #2b3040;border-radius:12px}
.ocr-box{background:#0f1115;border:1px solid #2b3040;border-radius:12px;padding:12px;margin-bottom:10px}
.ocr-label{color:var(--muted);font-size:.75rem;text-transform:uppercase;letter-spacing:.04em}
.ocr-text{font-size:1.6rem;font-weight:700;min-height:2.2rem;margin-top:4px;word-break:break-word;color:var(--ok)}
.ocr-hist{color:var(--muted);font-size:.8rem;margin-top:6px;min-height:1.1rem}
button.small-btn{width:auto;padding:8px 14px;margin:0;font-size:.85rem;border-radius:10px}
#camView{width:100%;display:none;border-radius:12px;background:#000;margin-top:10px}
</style>
</head>
<body>
<h1>Robot Control — ROS 2</h1>
<div class="status"><span class="dot" id="dot"></span><span id="status">Connecting...</span></div>
<div class="seg"><button id="modeGyro" class="on">Gyroscope</button><button id="modeArrows">Arrows</button></div>

<div class="card" id="motors">
 <div class="row"><div class="label">Motor 1</div><select data-i="0"><option>yaw</option><option>pitch</option><option selected>roll</option></select><label class="inv"><input type="checkbox" data-inv="0">invert</label><div class="bar"><div id="b0"></div></div><div class="val" id="v0">512</div></div>
 <div class="row"><div class="label">Motor 2</div><select data-i="1"><option>yaw</option><option>pitch</option><option>roll</option></select><label class="inv"><input type="checkbox" data-inv="1">invert</label><div class="bar"><div id="b1"></div></div><div class="val" id="v1">512</div></div>
 <div class="row"><div class="label">Motor 3</div><select data-i="2"><option>yaw</option><option selected>pitch</option><option>roll</option></select><label class="inv"><input type="checkbox" data-inv="2">invert</label><div class="bar"><div id="b2"></div></div><div class="val" id="v2">512</div></div>
</div>

<div class="card">
 <div>Control range: <b id="rangeVal">60</b> degrees from centre</div>
 <input type="range" id="range" min="20" max="90" value="60">
 <div class="hint">Motor movements are always limited to ±90° from mechanical centre. A lower control range increases sensitivity.</div>
</div>

<div id="gyroUI">
 <button id="startBtn">Start sensors</button>
 <button class="secondary" id="zeroBtn">Zero (set current position as centre)</button>
 <button id="holdBtn">Hold to move robot</button>
 <div class="hint">The robot only follows the phone's movements while you hold the button.</div>
</div>

<div id="arrowUI" style="display:none">
 <div class="pad">
  <button data-key="ccw">⟲<small>Q</small></button><button data-key="up">▲</button><button data-key="cw">⟳<small>E</small></button>
  <button data-key="left">◀</button><button data-key="down">▼</button><button data-key="right">▶</button>
 </div>
 <div class="card"><div>Arrow speed: <b id="speedVal">60</b>°/s</div><input type="range" id="speed" min="10" max="150" value="60"></div>
 <button class="secondary" id="centerBtn">Center all motors</button>
 <div class="hint">Keyboard: ↑/↓ pitch, ←/→ yaw, Q/E roll. Axis mapping is set by the dropdowns.</div>
</div>

<div class="card" id="camUI">
 <div class="pen-head">
  <div class="pen-title">Camera</div>
  <select id="camSelect"><option value="">Off</option></select>
 </div>
 <img id="camView" alt="Camera stream">
 <div class="hint" id="camMsg">No cameras found</div>
</div>

<div class="card" id="penUI">
 <div class="pen-head">
  <div>
   <div class="pen-title">Pen Viewer &amp; OCR</div>
   <div class="pen-meta" id="penMeta">Waiting for /pen_position...</div>
  </div>
  <button class="secondary small-btn" id="clearPenBtn">Clear</button>
 </div>
 <canvas id="penCanvas" width="420" height="420"></canvas>
 <div class="ocr-box">
  <div class="ocr-label">Recognized Text (/pen_text)</div>
  <div class="ocr-text" id="ocrText">—</div>
  <div class="ocr-hist" id="ocrHist">History: —</div>
 </div>
</div>

<script>
(function(){
 const $=id=>document.getElementById(id);
 const DEVICE='manipulator';
 const HALF=307, LO=205, HI=819;
 const cfgs={
  gyro:  [{axis:'roll',inv:false},{axis:'yaw',inv:false},{axis:'pitch',inv:false}],
  arrows:[{axis:'pitch',inv:false},{axis:'roll',inv:true},{axis:'yaw',inv:false}]
 };
 let cfg=cfgs.gyro;
 let ori={a:0,b:0,g:0},zeroM=null,lastYaw=0,lastRoll=0,gotSensor=false,sensorsOn=false;
 let smooth=[512,512,512],active=false,range=60,mode='gyro',arrowSpeed=60;
 let inflight=false,lastSentStr='',lastGoals=null,dirty=false,lastTick=performance.now();
 let virt={yaw:0,pitch:0,roll:0};
 let held={up:false,down:false,left:false,right:false,ccw:false,cw:false},padBtn={};
 const hold=$('holdBtn');
 function status(t,on){$('status').textContent=t;$('dot').className='dot'+(on?' on':'');}
 function clamp(v){return Math.max(LO,Math.min(HI,v));}
 function rotMatrix(a,b,g){
   const r=Math.PI/180,x=b*r,y=g*r,z=a*r,cX=Math.cos(x),sX=Math.sin(x),cY=Math.cos(y),sY=Math.sin(y),cZ=Math.cos(z),sZ=Math.sin(z);
   return [[cZ*cY-sZ*sX*sY,-cX*sZ,cZ*sY+cY*sZ*sX],
           [cY*sZ+cZ*sX*sY,cZ*cX,sZ*sY-cZ*cY*sX],
           [-cX*sY,sX,cX*cY]];
 }
 function mulT(A,B){
   const C=[[0,0,0],[0,0,0],[0,0,0]];
   for(let i=0;i<3;i++)for(let j=0;j<3;j++)for(let k=0;k<3;k++)C[i][j]+=A[k][i]*B[k][j];
   return C;
 }
 function setZero(){if(!gotSensor)return;zeroM=rotMatrix(ori.a,ori.b,ori.g);lastYaw=0;lastRoll=0;status('Sensors ready — pose zeroed',true);}
 function devs(){
   if(!zeroM)return {yaw:0,pitch:0,roll:0};
   const R=mulT(zeroM,rotMatrix(ori.a,ori.b,ori.g)),d=180/Math.PI,s=Math.max(-1,Math.min(1,R[2][1]));
   if(Math.abs(s)<.98){lastRoll=Math.atan2(-R[2][0],R[2][2])*d;lastYaw=Math.atan2(-R[0][1],R[1][1])*d;}
   return {pitch:Math.asin(s)*d,roll:lastRoll,yaw:lastYaw};
 }
 function setHeld(k,v){held[k]=v;if(padBtn[k])padBtn[k].classList.toggle('down',v);}
 function clearHeld(){Object.keys(held).forEach(k=>setHeld(k,false));}
 function clampVirt(){Object.keys(virt).forEach(k=>virt[k]=Math.max(-range,Math.min(range,virt[k])));}
 document.querySelectorAll('.pad button').forEach(b=>{
   const k=b.dataset.key;padBtn[k]=b;
   const on=e=>{e.preventDefault();setHeld(k,true);},off=e=>{e.preventDefault();setHeld(k,false);};
   b.addEventListener('pointerdown',on);b.addEventListener('pointerup',off);
   b.addEventListener('pointercancel',off);b.addEventListener('pointerleave',off);
   b.addEventListener('contextmenu',e=>e.preventDefault());
 });
 const KEYMAP={ArrowUp:'up',ArrowDown:'down',ArrowLeft:'left',ArrowRight:'right',q:'ccw',e:'cw'};
 function keyName(e){return KEYMAP[e.key]||KEYMAP[(e.key||'').toLowerCase()];}
 window.addEventListener('keydown',e=>{
   if(mode!=='arrows'||e.ctrlKey||e.metaKey||e.altKey)return;
   const t=e.target,tag=t&&t.tagName;
   if(tag==='SELECT'||(tag==='INPUT'&&t.type==='range'))return;
   const k=keyName(e);if(!k)return;e.preventDefault();setHeld(k,true);
 });
 window.addEventListener('keyup',e=>{const k=keyName(e);if(k)setHeld(k,false);});
 window.addEventListener('blur',clearHeld);
 function syncMotorUI(){
  document.querySelectorAll('select[data-i]').forEach(s=>s.value=cfg[+s.dataset.i].axis);
  document.querySelectorAll('input[data-inv]').forEach(c=>c.checked=cfg[+c.dataset.inv].inv);
 }
 function setMode(m){
   if(m===mode)return;clearHeld();active=false;hold.classList.remove('active');hold.textContent='Hold to move robot';
   cfg=cfgs[m];syncMotorUI();
   if(m==='arrows'){
     if(lastGoals){for(let i=0;i<3;i++){let dev=(lastGoals[i]-512)/HALF*range;virt[cfg[i].axis]=cfg[i].inv?-dev:dev;}smooth=lastGoals.slice();}
     else{virt={yaw:0,pitch:0,roll:0};smooth=[512,512,512];}
     clampVirt();dirty=false;
   }
   mode=m;$('gyroUI').style.display=m==='gyro'?'':'none';$('arrowUI').style.display=m==='arrows'?'':'none';
   $('modeGyro').classList.toggle('on',m==='gyro');$('modeArrows').classList.toggle('on',m==='arrows');
 }
 $('modeGyro').addEventListener('click',()=>setMode('gyro'));$('modeArrows').addEventListener('click',()=>setMode('arrows'));
 document.querySelectorAll('select[data-i]').forEach(s=>s.addEventListener('change',()=>{cfg[+s.dataset.i].axis=s.value;s.blur();}));
 document.querySelectorAll('input[data-inv]').forEach(c=>c.addEventListener('change',()=>{cfg[+c.dataset.inv].inv=c.checked;}));
 $('range').addEventListener('input',e=>{const old=range;range=+e.target.value;$('rangeVal').textContent=range;for(let k in virt)virt[k]=virt[k]*range/old;});
 $('range').addEventListener('change',e=>e.target.blur());$('speed').addEventListener('input',e=>{arrowSpeed=+e.target.value;$('speedVal').textContent=arrowSpeed;});$('speed').addEventListener('change',e=>e.target.blur());

 const penCanvas=$('penCanvas');
 const penCtx=penCanvas.getContext('2d');
 let penData={strokes:[],char_done:true,age_ms:-1,bounds:{x_min:-0.85,x_max:0.665,y_min:0.10,y_max:1.00}};

 function drawPen(){
   const w=penCanvas.width,h=penCanvas.height;
   const b=penData.bounds||{x_min:-0.85,x_max:0.665,y_min:0.10,y_max:1.00};
   const dx=(b.x_max-b.x_min)||1, dy=(b.y_max-b.y_min)||1;
   penCtx.fillStyle='#140f0f';
   penCtx.fillRect(0,0,w,h);

   // Subtle reference grid
   penCtx.strokeStyle='rgba(255,255,255,0.06)';
   penCtx.lineWidth=1;
   for(let i=1;i<4;i++){
     const p=Math.round(w*i/4);
     penCtx.beginPath();penCtx.moveTo(p,0);penCtx.lineTo(p,h);penCtx.stroke();
     penCtx.beginPath();penCtx.moveTo(0,p);penCtx.lineTo(w,p);penCtx.stroke();
   }

   const toPx=pt=>[
     ((pt.x-b.x_min)/dx)*w,
     ((pt.y-b.y_min)/dy)*h
   ];

   const strokes=penData.strokes||[];
   strokes.forEach((stroke,idx)=>{
     if(!stroke||!stroke.length)return;
     const isActive=(idx===strokes.length-1)&&!penData.char_done;
     const col=isActive?'#4f8cff':'#e8eaf0';
     penCtx.strokeStyle=col;
     penCtx.fillStyle=col;
     penCtx.lineWidth=2.5;
     penCtx.lineJoin='round';
     penCtx.lineCap='round';

     if(stroke.length>1){
       penCtx.beginPath();
       stroke.forEach((pt,i)=>{
         const [px,py]=toPx(pt);
         if(i===0)penCtx.moveTo(px,py);
         else penCtx.lineTo(px,py);
       });
       penCtx.stroke();
     }
     stroke.forEach(pt=>{
       const [px,py]=toPx(pt);
       penCtx.beginPath();
       penCtx.arc(px,py,3,0,Math.PI*2);
       penCtx.fill();
     });
   });

   const totalPts=strokes.reduce((acc,s)=>acc+(s?s.length:0),0);
   if(penData.age_ms>=0&&penData.age_ms<5000){
     $('penMeta').textContent=`${strokes.length} stroke(s), ${totalPts} pts • ${penData.char_done?'char done':'writing'}`;
   }else{
     $('penMeta').textContent=totalPts>0?`${strokes.length} stroke(s), ${totalPts} pts (idle)`:'Waiting for /pen_position...';
   }
 }

 function pollPen(){
   fetch('/api/pen/strokes',{cache:'no-store'})
     .then(r=>r.ok?r.json():null)
     .then(d=>{if(d){penData=d;drawPen();}})
     .catch(()=>{});

   fetch('/api/pen/ocr',{cache:'no-store'})
     .then(r=>r.ok?r.json():null)
     .then(o=>{
       if(!o)return;
       $('ocrText').textContent=o.text&&o.text.length?o.text:'(empty)';
       const hist=Array.isArray(o.history)&&o.history.length?o.history.join(' · '):'—';
       $('ocrHist').textContent='History: '+hist;
     })
     .catch(()=>{});
 }

 $('clearPenBtn').addEventListener('click',()=>{
   fetch('/api/pen/clear',{method:'POST',cache:'no-store'})
     .then(()=>{penData.strokes=[];penData.char_done=true;drawPen();})
     .catch(()=>{});
 });
 drawPen();

 // ---- Camera viewer ----
 const camSel=$('camSelect'),camImg=$('camView'),camMsg=$('camMsg');
 let camId='',camSig='',camRetry=null;
 function camStop(){clearTimeout(camRetry);camImg.removeAttribute('src');camImg.style.display='none';}
 function camStart(){
   clearTimeout(camRetry);
   if(camId===''||document.hidden){camStop();return;}
   camImg.style.display='block';
   camMsg.textContent='Connecting...';
   camImg.src='/api/cam/'+camId+'/stream?t='+Date.now();
 }
 camImg.onload=()=>{if(camId!=='')camMsg.textContent='Live — '+camSel.options[camSel.selectedIndex].text;};
 camImg.onerror=()=>{if(camId==='')return;camMsg.textContent='Stream lost — retrying...';camRetry=setTimeout(camStart,2000);};
 camSel.addEventListener('change',()=>{camId=camSel.value;camStart();camSel.blur();});
 document.addEventListener('visibilitychange',camStart);
 function refreshCams(){
   fetch('/api/cameras',{cache:'no-store'}).then(r=>r.ok?r.json():null).then(list=>{
     if(!list)return;
     const sig=JSON.stringify(list);
     if(sig===camSig)return;          // unchanged: don't rebuild (would close an open dropdown)
     camSig=sig;
     camSel.innerHTML='';
     const off=document.createElement('option');off.value='';off.textContent='Off';camSel.appendChild(off);
     list.forEach(c=>{const o=document.createElement('option');o.value=c.id;o.textContent='Camera '+c.id+(c.name?' — '+c.name:'');camSel.appendChild(o);});
     if(camId!==''&&!list.some(c=>String(c.id)===camId)){camId='';camStop();}
     camSel.value=camId;
     camMsg.textContent=!list.length?'No cameras found':(camId===''?'Select a camera to view':camMsg.textContent);
   }).catch(()=>{});
 }
 refreshCams();setInterval(refreshCams,5000);

 function ping(){
   fetch('/api/'+DEVICE+'/state').then(r=>{if(!r.ok)throw Error();return r.json();})
     .then(s=>status(s.online?'Connected — '+DEVICE+' online':'Server reachable — '+DEVICE+' offline',s.online))
     .catch(()=>status('Cannot reach robot server',false));
 }
 function sendGoals(goals){
   if(inflight)return;inflight=true;lastGoals=goals.slice();lastSentStr=goals.join(',');
   fetch('/api/'+DEVICE+'/cmd',{method:'POST',headers:{'Content-Type':'text/plain'},body:lastSentStr})
     .then(r=>{if(!r.ok)throw Error();})
     .catch(()=>{lastSentStr='';status('Cannot reach robot server',false);})
     .finally(()=>{inflight=false;});
 }
 async function start(){
   if(!window.isSecureContext){status('Needs HTTPS to read motion sensors',false);return;}
   try{
     if(typeof DeviceOrientationEvent!=='undefined'&&typeof DeviceOrientationEvent.requestPermission==='function'){
       const result=await DeviceOrientationEvent.requestPermission();if(result!=='granted'){status('Motion permission denied',false);return;}
     }
   }catch(e){status('Permission error: '+e.message,false);return;}
   window.addEventListener('deviceorientation',e=>{
     if(e.alpha===null&&e.beta===null)return;
     ori.a=e.alpha||0;ori.b=e.beta||0;ori.g=e.gamma||0;
     if(!gotSensor){gotSensor=true;setZero();}
   });
   sensorsOn=true;$('startBtn').style.display='none';
   setTimeout(()=>{if(!gotSensor)status('No sensor data — check browser permissions',false);},2000);
 }
 $('startBtn').addEventListener('click',start);
 $('zeroBtn').addEventListener('click',setZero);$('centerBtn').addEventListener('click',()=>{virt={yaw:0,pitch:0,roll:0};dirty=true;});
 function down(e){e.preventDefault();active=true;hold.classList.add('active');hold.textContent='Moving...';}
 function up(e){e.preventDefault();active=false;hold.classList.remove('active');hold.textContent='Hold to move robot';}
 hold.addEventListener('pointerdown',down);hold.addEventListener('pointerup',up);
 hold.addEventListener('pointercancel',up);hold.addEventListener('pointerleave',up);
 hold.addEventListener('contextmenu',e=>e.preventDefault());
 setInterval(()=>{
   const now=performance.now(),dt=Math.min(.1,(now-lastTick)/1000);lastTick=now;
   let d;
   if(mode==='arrows'){
     const dy=(held.right?1:0)-(held.left?1:0),dp=(held.up?1:0)-(held.down?1:0),dr=(held.cw?1:0)-(held.ccw?1:0);
     if(Object.values(held).some(Boolean))dirty=true;
     const step=arrowSpeed*dt;virt.yaw+=dy*step;virt.pitch+=dp*step;virt.roll+=dr*step;clampVirt();d=virt;
   }else d=devs();
   const goals=[];let settled=true;
   for(let i=0;i<3;i++){
     let dev=d[cfg[i].axis];if(cfg[i].inv)dev=-dev;
     const target=clamp(512+(dev/range)*HALF);
     smooth[i]+=(target-smooth[i])*.35;
     if(Math.abs(target-smooth[i])>.5)settled=false;
     goals.push(Math.round(smooth[i]));
     $('v'+i).textContent=goals[i];$('b'+i).style.left=((goals[i]-LO)/(HI-LO)*100)+'%';
   }
   if(mode==='arrows'){
     if(dirty){if(goals.join(',')!==lastSentStr)sendGoals(goals);else if(settled)dirty=false;}
   }else if(sensorsOn&&active){sendGoals(goals);}
 },40);
 ping();setInterval(ping,3000);
 pollPen();setInterval(pollPen,120);
})();
</script>
</body>
</html>
)HTML";