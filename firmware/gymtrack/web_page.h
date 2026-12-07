// Phone page served at http://192.168.3.1 on the GymTrack Wi-Fi network.
#pragma once

static const char WEB_PAGE[] = R"HTML(<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>GymTrack</title>
<style>
:root{--bg:#111418;--card:#1b2027;--fg:#e8eaed;--mut:#8a939e;--acc:#4fb3ff;--ok:#3ecf8e;--bad:#ff6b6b}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--fg);font:16px system-ui,sans-serif;padding:12px;max-width:560px;margin:auto}
h1{font-size:20px;margin:4px 0 12px;display:flex;justify-content:space-between;align-items:center}
.card{background:var(--card);border-radius:12px;padding:14px;margin-bottom:12px}
.card h2{font-size:13px;text-transform:uppercase;letter-spacing:.06em;color:var(--mut);margin:0 0 10px}
button{background:var(--acc);color:#000;border:0;border-radius:8px;padding:10px 14px;font-size:15px;font-weight:600}
button.off{background:#333b45;color:var(--fg)}button.bad{background:var(--bad)}
.row{display:flex;gap:8px;align-items:center;flex-wrap:wrap}
.bar{display:flex;align-items:center;gap:8px;margin:4px 0;font-size:14px}.bar span{width:84px}
.bar div{flex:1;height:10px;background:#2a313a;border-radius:5px;overflow:hidden}.bar i{display:block;height:100%;background:var(--acc)}
.big{font-size:56px;font-weight:700;line-height:1}.mut{color:var(--mut);font-size:14px}
table{width:100%;border-collapse:collapse;font-size:14px}td,th{padding:6px 4px;text-align:left;border-bottom:1px solid #2a313a}th{color:var(--mut);font-weight:500}
select,input{background:#0d1014;color:var(--fg);border:1px solid #333b45;border-radius:8px;padding:9px;font-size:15px}
#bat{font-size:14px;font-weight:500}#conn{width:10px;height:10px;border-radius:5px;background:var(--bad);display:inline-block;margin-right:6px}
a{color:var(--acc)}
</style></head><body>
<h1><span><i id="conn"></i><span id="name">GymTrack</span></span><span id="bat">-</span></h1>

<div class="card"><h2>Live</h2>
<div class="row" style="justify-content:space-between"><div><div class="big" id="reps">-</div><div class="mut" id="setinfo">-</div></div>
<button id="inf" onclick="tog()">-</button></div>
<div id="bars" style="margin-top:12px"></div></div>

<div class="card"><h2>Sets</h2><table><thead><tr><th>Exercise</th><th>Reps</th><th>Time</th><th>s/rep</th></tr></thead><tbody id="sets"></tbody></table>
<div class="row" style="margin-top:10px"><button class="off" onclick="if(confirm('Clear sets?'))get('/api/sets/clear')">Clear</button></div></div>

<div class="card"><h2>Record data</h2>
<div class="row"><select id="lab"><option>ArmCurl</option><option>BenchPress</option><option>Squat</option><option>Other</option><option>custom</option></select>
<input id="custom" placeholder="label" maxlength="15" style="width:110px;display:none">
<button id="rec" onclick="rec()">Start</button></div>
<div class="mut" id="loginfo" style="margin-top:8px">-</div>
<table style="margin-top:8px"><tbody id="logs"></tbody></table>
<div class="row" style="margin-top:10px"><button class="off" onclick="if(confirm('Delete ALL recordings?'))get('/api/log/clear')">Delete all</button></div></div>

<div class="card"><details><summary class="mut">Settings</summary>
<p class="mut">Model</p><div class="row"><select id="model" onchange="get('/api/model?ei='+(this.value=='edge-impulse'?1:0))"><option value="edge-impulse">Edge Impulse</option><option value="own">Own (RecGym MLP)</option></select></div>
<p class="mut">RecGym units per g (acc) and per deg/s (gyro).</p>
<div class="row"><input id="ka" size="8"><input id="kg" size="8"><button class="off" onclick="get('/api/cal?ka='+ka.value+'&kg='+kg.value)">Set</button></div></details></div>

<div class="card"><h2>Power</h2><p id="batinfo">-</p>
<p class="mut">Press the reset button on the board to turn it back on. Sets are not kept.</p>
<label class="mut"><input type="checkbox" id="ao" onchange="get('/api/autooff?on='+(this.checked?1:0))"> Turn off after 15 min on battery with no page open, no set and no recording</label>
<div class="row" style="margin-top:10px"><button class="off" onclick="off()">Turn off</button></div></div>

<script>
const EX=['Arm curl','Bench press','Squat','Other'];
let st=null,calSet=0;
const $=id=>document.getElementById(id);
// the board has very few sockets and may drop a kept-alive connection: retry
async function f(p){for(let i=0;i<3;i++){try{return await fetch(p)}catch(e){await new Promise(r=>setTimeout(r,250))}}throw new Error('unreachable')}
const fmt=s=>s>=60?Math.floor(s/60)+'m'+String(Math.round(s%60)).padStart(2,'0'):Math.round(s)+'s';
async function get(p){try{await f(p)}catch(e){}poll(1)}
function tog(){get('/api/infer?on='+(st&&st.inf?0:1))}
async function off(){if(!confirm('Turn GymTrack off? Press the reset button on the board to turn it back on.'))return;
  try{await f('/api/off')}catch(e){}clearTimeout(timer);poll=()=>{};
  document.body.innerHTML='<h1>GymTrack is off</h1><p class="mut">Press the reset button on the board to turn it back on, then rejoin its Wi-Fi.</p>'}
lab.onchange=()=>{custom.style.display=lab.value=='custom'?'':'none'};
function rec(){if(st&&st.log.on)get('/api/log/stop');else{const l=lab.value=='custom'?custom.value:lab.value;get('/api/log/start?label='+encodeURIComponent(l||'unlabeled'))}}
async function dl(i,name){
  const b=await(await f('/api/log/'+i+'.bin')).arrayBuffer(),d=new DataView(b),n=b.byteLength>>4;
  const out=['timestamp,accX,accY,accZ,gyrX,gyrY,gyrZ'];const t0=n?d.getUint32(0,true):0;
  for(let k=0;k<n;k++){const o=k*16,r=[d.getUint32(o,true)-t0];
    for(let j=0;j<3;j++)r.push((d.getInt16(o+4+2*j,true)/8192).toFixed(4));
    for(let j=0;j<3;j++)r.push((d.getInt16(o+10+2*j,true)/16.384).toFixed(2));out.push(r.join(','))}
  const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([out.join('\n')],{type:'text/csv'}));
  a.download=name+'.csv';a.click()}
function render(){
  if(st.name){$('name').textContent=st.name;document.title=st.name}
  const b=st.bat;$('bat').textContent=b.pct+'% '+b.v.toFixed(2)+'V'+(b.chg>=0&&b.chg<=3?' ⚡':'');
  $('batinfo').textContent=(b.avg<0?'Using '+(-b.avg)+' mA (average)'+(b.tte>0?' · about '+(b.tte/3600).toFixed(1)+' h left':''):'Charging at '+b.avg+' mA')+' · '+b.mah+' of '+b.full+' mAh';
  if(document.activeElement!==$('ao'))$('ao').checked=!!st.ao;
  $('inf').textContent=st.inf?'Stop':'Start detection';$('inf').className=st.inf?'bad':'';
  if(st.set.ex>=0){$('reps').textContent=st.set.reps;$('setinfo').textContent=EX[st.set.ex]+' · '+fmt(st.set.t)}
  else{$('reps').textContent=st.inf?'–':'off';$('setinfo').textContent=st.inf?'waiting for an exercise':'detection off'}
  $('bars').innerHTML=st.p.map((p,i)=>`<div class="bar"><span>${EX[i]}</span><div><i style="width:${p*100}%;${i==st.wc?'':'opacity:.45'}"></i></div></div>`).join('');
  $('sets').innerHTML=st.sets.map(s=>`<tr><td>${EX[s[0]]}</td><td>${s[1]}</td><td>${fmt(s[2])}</td><td>${s[1]?(s[2]/s[1]).toFixed(1):'-'}</td></tr>`).join('')||'<tr><td class="mut" colspan=4>no sets yet</td></tr>';
  const L=st.log;$('rec').textContent=L.on?'Stop':'Start';$('rec').className=L.on?'bad':'';
  $('loginfo').textContent=(L.on?'● recording '+L.label+' '+fmt(L.t)+' · '+L.n+' samples'+(L.full?' · FLASH FULL':''):'not recording')+' · '+(L.free/1048576).toFixed(1)+' MB free';
  $('logs').innerHTML=st.logs.map(l=>`<tr><td>#${l[0]} ${l[1]}</td><td>${fmt(l[2])}</td><td><a href="#" onclick="dl(${l[0]},'${l[1]}_${l[0]}');return false">CSV</a></td></tr>`).join('');
  if(!calSet){ka.value=st.ka;kg.value=st.kg;calSet=1}
  if(document.activeElement!==model)model.value=st.model;
}
let timer;
async function poll(once){clearTimeout(timer);
  try{st=await(await f('/api/state')).json();render();$('conn').style.background='var(--ok)'}catch(e){$('conn').style.background='var(--bad)'}
  timer=setTimeout(poll,700)}
poll();
</script></body></html>
)HTML";
