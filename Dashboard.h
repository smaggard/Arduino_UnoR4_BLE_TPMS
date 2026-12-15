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
details{margin-top:14px;padding:16px;background:#1c2530;border-radius:14px}
summary,button{cursor:pointer}label{display:block;font-size:14px;margin-top:14px}
input,button{box-sizing:border-box;width:100%;padding:11px;border-radius:7px;font:16px monospace;margin-top:5px;background:#10151b;color:#fff;border:1px solid #607287}
button{margin-top:14px;background:#6ce4bb;color:#10151b;font:600 16px system-ui}button:disabled{opacity:.55}
output{display:block;margin-top:10px;color:#ffca98}
</style>
<header><h1>Tire monitor</h1><span id="live">Connecting</span></header>
<main></main><footer>Waiting for data</footer>
<details><summary>Bluetooth tire addresses</summary>
<form id="editor" autocomplete="off">
<div id="fields"></div>
<label>Edit password<input type="password" id="key" autocomplete="off" required maxlength="64"></label>
<button disabled>Save addresses</button>
<output role="status">Loading addresses...</output>
</form></details>
<script>
const $=s=>document.querySelector(s),names=['Left front','Right front','Left rear','Right rear'];
const form=$('#editor'),msg=$('output'),save=$('button');
$('#fields').innerHTML=names.map((n,i)=>'<label>'+n+'<input id="mac'+i+'" required maxlength="17" spellcheck="false" placeholder="AA:BB:CC:DD:EE:FF"></label>').join('');
const fields=names.map((_,i)=>$('#mac'+i));
let loaded=false;
form.onsubmit=async e=>{
 e.preventDefault();
 if(save.disabled)return;
 const a=fields.map(f=>f.value.trim().toUpperCase().replaceAll('-',':'));
 if(a.some(v=>!/^([0-9A-F]{2}:){5}[0-9A-F]{2}$/.test(v)||['00:00:00:00:00:00','FF:FF:FF:FF:FF:FF'].includes(v))||new Set(a).size!==4){
 msg.textContent='Enter four different valid Bluetooth addresses.';return}
 save.disabled=true;fields.forEach(f=>f.readOnly=true);msg.textContent='Saving...';
 try{
 const r=await fetch('/addresses',{method:'POST',headers:{'X-TPMS-Edit':'1'},body:a.join(',')+'\n'+$('#key').value,signal:AbortSignal.timeout(6000)});
 if(r.ok){fields.forEach((f,i)=>f.value=a[i]);msg.textContent='Saved. Changed wheels will wait for fresh readings.'}
 else msg.textContent=r.status===403?'Check the edit password.':r.status===500?'Storage check failed. Settings were not applied.':'Check all four addresses and the password length.';
 }catch(e){msg.textContent='Save unconfirmed. Reload to check the stored addresses.'}
 finally{$('#key').value='';save.disabled=false;fields.forEach(f=>f.readOnly=false)}
};
async function refresh(){
try{
const r=await fetch('/api',{signal:AbortSignal.timeout(3500),cache:'no-store'}),d=await r.json();
if(!loaded){
 fields.forEach((f,i)=>{f.value=d.addresses[i];f.readOnly=!d.editable});
 save.disabled=!d.editable;$('#key').disabled=!d.editable;
 msg.textContent=d.editable?'Use AA:BB:CC:DD:EE:FF. Save only while parked.':'Editing disabled. Set EDIT_PASSWORD in Secrets.h.';
 loaded=true;
}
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