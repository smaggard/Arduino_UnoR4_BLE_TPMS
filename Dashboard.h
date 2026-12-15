#pragma once
static const char dashboard[] = R"PAGE(<!doctype html>
<meta name="viewport" content="width=device-width,initial-scale=1"><title>TPMS / Live</title>
<style>
body{max-width:680px;margin:auto;padding:5vw;background:#10151b;color:#f6f8fc;font:16px system-ui;font-variant-numeric:tabular-nums}
header,section{display:flex;justify-content:space-between;align-items:center}
main{display:grid;grid-template-columns:1fr 1fr;gap:12px}
article,footer{background:#1c2530;padding:clamp(10px,3vw,24px);border-radius:14px}
strong{font-size:clamp(30px,7vw,54px);letter-spacing:-1px}
p,footer{line-height:1.8;color:#b7c7d8}b{font-size:12px;color:#ffac70}.OK,#live{color:#6ce4bb}
small{font-size:12px;color:#a8bacd}footer{margin-top:14px}h1{letter-spacing:-1px}
</style>
<header><h1>Tire monitor</h1><span id="live">Connecting</span></header>
<main></main><footer>Waiting for data</footer>
<script>
const $=s=>document.querySelector(s),names=['Left front','Right front','Left rear','Right rear'];
async function refresh(){
try{
const r=await fetch('/api',{signal:AbortSignal.timeout(3500),cache:'no-store'}),d=await r.json();
$('main').innerHTML=d.tires.map((t,i)=>{
const ok=['LOW','OK'].includes(t.state);
return '<article><section>'+names[i]+' <b class="'+t.state+'">'+t.state+'</b></section><p><strong>'+(ok?(t.psi10/10).toFixed(1):'--')+'</strong> psi<br>'+(ok?(t.f10/10).toFixed(1):'--')+' &deg;F</p><small>'+(t.count?t.age+'s ago':'No reading')+'<br>'+t.count+' packets / '+t.bad+' rejected</small></article>'
}).join('');
$('footer').innerHTML='A0 '+(d.mv[0]/1000).toFixed(2)+' V &nbsp; A1 '+(d.mv[1]/1000).toFixed(2)+' V<br>BLE '+(d.ble?'scanning':'offline')+' &middot; CAN '+(d.can?'initialized':'offline')+' &middot; Watchdog '+(d.wdt?'on':'off')+'<br>CAN writes failed '+d.errors+' / dropped '+d.drops+' / starts '+d.starts;
$('#live').textContent='Live / 2s';
}catch(e){$('#live').textContent='Offline';$('main').textContent='';$('footer').textContent='Connection lost. Readings unavailable.'}
setTimeout(refresh,2000)}
refresh()
</script>)PAGE";