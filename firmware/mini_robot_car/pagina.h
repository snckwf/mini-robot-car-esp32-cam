// mini_robot_car - pagina di comando servita dalla DevKit (http://192.168.4.1)
// Revisione 18/11/2026: joystick a un solo dito, rilascio quando la pagina va in secondo piano, controllo della
// connessione (riconnessione se non arriva lo stato per 2 s), J non accodati su rete lenta, tarature aggiornate
// sul posto, video riavviato dopo una riconnessione.
// 18/11/2026 (proposte 1, 2, 5): stato "ALTRO PILOTA" e joystick grigio quando guida un altro telefono; avviso
// batteria dal firmware (campo "b") e giallo sotto 6,6 V; pulsante "Riavvia video" e controllo del video fermo
// tramite http://192.168.4.2/stato (numero di frame inviati, letto ogni 2 s).
#pragma once
const char PAGINA[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="it"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>mini_robot_car</title>
<style>
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{margin:0;font-family:system-ui,sans-serif;background:#14181d;color:#e8edf2;user-select:none;-webkit-user-select:none;-webkit-touch-callout:none;overscroll-behavior:none}
main{max-width:520px;margin:0 auto;padding:10px}
#video{width:100%;aspect-ratio:4/3;background:#000;border-radius:12px;display:block;object-fit:contain}
.riga{display:flex;gap:8px;margin-top:8px}
.riga>*{flex:1}
button{font:inherit;font-weight:600;padding:12px 6px;border:0;border-radius:10px;background:#2a323c;color:#e8edf2;touch-action:manipulation}
button.on{background:#0f766e}
#stop{background:#b91c1c;font-size:1.1em}
#info{display:flex;justify-content:space-between;gap:6px;margin-top:8px;font-variant-numeric:tabular-nums}
#info span{background:#1f262e;border-radius:8px;padding:6px 8px;flex:1;text-align:center;font-size:.9em}
#info .all{background:#b45309}
#info .avv{background:#854d0e}
#pad.altro{opacity:.35;filter:grayscale(1)}
#rVideo{padding:8px 6px;font-size:.9em}
#pad{position:relative;width:220px;height:220px;margin:14px auto 6px;border-radius:50%;background:#1f262e;border:2px solid #36414d;touch-action:none}
#pomo{position:absolute;width:80px;height:80px;border-radius:50%;background:#0f766e;left:70px;top:70px;pointer-events:none}
details{margin-top:12px;background:#1f262e;border-radius:10px;padding:8px 10px}
summary{font-weight:600}
.tar{display:grid;grid-template-columns:1fr 90px;gap:6px;margin-top:8px;align-items:center;font-size:.9em}
.tar input{font:inherit;padding:6px;border-radius:6px;border:1px solid #36414d;background:#14181d;color:#e8edf2;width:100%;user-select:text;-webkit-user-select:text}
#rete{font-size:.8em;opacity:.7;text-align:center;margin-top:8px}
#rete.off{color:#f87171;opacity:1}
</style></head><body><main>
<img id="video" alt="video">
<div class="riga"><button id="rVideo">&#8635; Riavvia video</button></div>
<div id="info"><span id="iStato">-</span><span id="iDist">- cm</span><span id="iBatt">- V</span></div>
<div class="riga"><button id="bMan">MANUALE</button><button id="bAuto">AUTONOMO</button><button id="stop">STOP</button></div>
<div class="riga"><button id="hSx">&#9664; Testa</button><button id="hC">Centro</button><button id="hDx">Testa &#9654;</button><button id="flash">Luce</button></div>
<div id="pad"><div id="pomo"></div></div>
<details><summary>Tarature</summary><div class="tar" id="tar"></div>
<div class="riga"><button id="salva">Salva tarature</button></div></details>
<div id="rete" class="off">non collegato</div>
</main><script>
const CAM='http://192.168.4.2';
const NOMI=['FERMO','MANUALE','AUTONOMO','BATTERIA SCARICA'];
const ETICHETTE={corr_sx:'Potenza motore SX %',corr_dx:'Potenza motore DX %',pwm_min:'PWM minimo di spunto',
v_max:'Velocità massima manuale',v_auto:'Velocità autonomo',t_gira:'Durata rotazione (ms)',h_c:'Testa centro (gradi)',
h_sx:'Testa sinistra (gradi)',h_dx:'Testa destra (gradi)',inv_sx:'Inverti motore SX (0/1)',inv_dx:'Inverti motore DX (0/1)',
k_batt:'Correzione batteria (1000 = nessuna)'};
const $=id=>document.getElementById(id);
let ws=null,jx=0,jy=0,luce=0,tMsg=0,giaCollegato=false,dito=null;
function manda(t){if(ws&&ws.readyState===1)ws.send(t)}
function scollegato(){
  $('rete').textContent='non collegato';$('rete').className='off';
  $('iStato').textContent='-';$('iStato').className='';
  $('bMan').className=$('bAuto').className='';
}
function collega(){
  if(ws){ws.onopen=ws.onclose=ws.onmessage=ws.onerror=null;try{ws.close()}catch(e){}}
  const s=new WebSocket('ws://'+location.hostname+':81/');ws=s;tMsg=Date.now();
  s.onopen=()=>{$('rete').textContent='collegato';$('rete').className='';tMsg=Date.now();
    if(giaCollegato)avviaVideo();               // dopo una caduta di rete riparte anche il video
    giaCollegato=true};
  s.onclose=()=>{if(ws!==s)return;scollegato();setTimeout(collega,1000)};
  s.onmessage=e=>{tMsg=Date.now();let m;try{m=JSON.parse(e.data)}catch(x){return}
    if(m.cfg)tarature(m.cfg);else stato(m)};
}
// la DevKit manda lo stato 5 volte al secondo: 2 s di silenzio = collegamento morto (es. robot riavviato)
setInterval(()=>{
  if(ws&&ws.readyState<=1&&Date.now()-tMsg>2500){scollegato();collega()}
},1000);
function stato(m){
  const altro=m.p===2;                           // un altro telefono ha il joystick
  $('iStato').textContent=m.s===3?NOMI[3]:(altro?'ALTRO PILOTA':(m.o?'OSTACOLO':(NOMI[m.s]||'-')));
  $('iStato').className=(m.o||m.s===3||altro)?'all':'';
  pad.className=altro?'altro':'';
  $('rete').textContent=m.p===1?'collegato - stai guidando tu':(altro?'collegato - guida un altro telefono':'collegato');
  $('iDist').textContent=(m.d>=400?'libero':m.d+' cm');
  $('iBatt').textContent=(m.v<3?'USB':m.v.toFixed(1)+' V');
  // rosso: sotto la soglia del firmware (6,4 V a riposo / 6,2 V sotto carico) o bloccato; giallo: sotto 6,6 V
  $('iBatt').className=(m.b||m.s===3)?'all':((m.v>=3&&m.v<6.6)?'avv':'');
  $('bMan').className=m.s===1?'on':'';$('bAuto').className=m.s===2?'on':'';
  $('hSx').className=m.h===1?'on':'';$('hC').className=m.h===0?'on':'';$('hDx').className=m.h===-1?'on':'';
}
function tarature(c){
  const t=$('tar');
  for(const k in c){
    let i=document.getElementById('c_'+k);
    if(!i){
      const l=document.createElement('label');l.textContent=ETICHETTE[k]||k;l.htmlFor='c_'+k;
      i=document.createElement('input');i.type='number';i.id='c_'+k;i.step='1';i.inputMode='numeric';
      i.onchange=()=>{const v=Math.round(Number(i.value));if(i.value!==''&&isFinite(v))manda('C '+k+' '+v)};
      t.append(l,i);
    }
    if(document.activeElement!==i)i.value=c[k];  // non sovrascrive il campo che si sta scrivendo
  }
}
$('bMan').onclick=()=>manda('M 1');
$('bAuto').onclick=()=>manda('M 2');
$('stop').onclick=()=>manda('S');
$('hSx').onclick=()=>manda('H 1');
$('hC').onclick=()=>manda('H 0');
$('hDx').onclick=()=>manda('H -1');
$('salva').onclick=()=>manda('W');
$('flash').onclick=()=>{luce=1-luce;$('flash').className=luce?'on':'';fetch(CAM+'/flash?on='+luce,{mode:'no-cors'}).catch(()=>{})};
const pad=$('pad'),pomo=$('pomo');
function muovi(e){
  const r=pad.getBoundingClientRect(),R=r.width/2,M=R-40;
  let dx=e.clientX-r.left-R,dy=e.clientY-r.top-R;
  const d=Math.hypot(dx,dy);if(d>M){dx*=M/d;dy*=M/d}
  pomo.style.left=(R-40+dx)+'px';pomo.style.top=(R-40+dy)+'px';
  jx=Math.round(dx/M*100);jy=Math.round(-dy/M*100);
  if(Math.abs(jx)<8)jx=0;if(Math.abs(jy)<8)jy=0;
}
function rilascia(){dito=null;jx=jy=0;pomo.style.left='70px';pomo.style.top='70px';manda('J 0 0')}
pad.addEventListener('pointerdown',e=>{
  if(dito!==null)return;                         // un solo dito alla volta sul joystick
  dito=e.pointerId;try{pad.setPointerCapture(dito)}catch(x){}
  e.preventDefault();muovi(e)});
pad.addEventListener('pointermove',e=>{if(e.pointerId===dito)muovi(e)});
for(const ev of ['pointerup','pointercancel','lostpointercapture'])
  pad.addEventListener(ev,e=>{if(e.pointerId===dito)rilascia()});
pad.addEventListener('contextmenu',e=>e.preventDefault());
// app in secondo piano, schermo spento, cambio scheda: joystick al centro
document.addEventListener('visibilitychange',()=>{if(document.hidden)rilascia()});
window.addEventListener('blur',()=>{if(dito!==null)rilascia()});
window.addEventListener('pagehide',rilascia);
// 20 Hz; se la rete e' lenta e i messaggi si accodano, salta l'invio (meglio il failsafe che comandi vecchi)
setInterval(()=>{if(ws&&ws.readyState===1&&ws.bufferedAmount===0)ws.send('J '+jx+' '+jy)},50);
const video=$('video');let tVideo=null,tAvvio=0,ultimiFrame=-1,tFrameNuovo=0;
function avviaVideo(){clearTimeout(tVideo);tAvvio=Date.now();ultimiFrame=-1;video.src=CAM+':81/stream?t='+Date.now()}
video.onerror=()=>{clearTimeout(tVideo);tVideo=setTimeout(avviaVideo,2000)};
$('rVideo').onclick=avviaVideo;
// Video fermo: con MJPEG il browser non segnala nulla, quindi si chiede alla CAM quanti frame ha inviato.
// Se il numero non cresce per 4 s (e lo stream e' partito da almeno 4 s) si riavvia lo stream.
setInterval(()=>{
  if(document.hidden)return;
  const ac=new AbortController(),to=setTimeout(()=>ac.abort(),1500);
  fetch(CAM+'/stato',{signal:ac.signal,cache:'no-store'}).then(r=>r.json()).then(j=>{
    clearTimeout(to);const ora=Date.now();
    if(j.f!==ultimiFrame){ultimiFrame=j.f;tFrameNuovo=ora;return}
    if(ora-tFrameNuovo>=4000&&ora-tAvvio>=4000)avviaVideo();
  }).catch(()=>clearTimeout(to));                // CAM non raggiungibile: ci pensa onerror dello stream
},2000);
avviaVideo();collega();
</script></body></html>)HTML";
