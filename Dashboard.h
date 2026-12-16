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
<label>WiFi / admin password<input type="password" id="key" autocomplete="off" required maxlength="64"></label>
<button disabled>Save addresses</button>
<output role="status">Loading addresses...</output>
</form></details>
<details><summary>Change WiFi / admin password</summary>
<form id="passwordForm">
<p>Use 8-63 printable ASCII characters without spaces or commas. Save while parked. The monitor will restart and disconnect all devices.</p>
<label>Current password<input id="currentKey" type="password" autocomplete="current-password" required maxlength="63"></label>
<label>New password<input id="newKey" type="password" autocomplete="new-password" required minlength="8" maxlength="63"></label>
<label>Confirm new password<input id="repeatKey" type="password" autocomplete="new-password" required minlength="8" maxlength="63"></label>
<button id="changeKey">Save and restart</button>
<output id="keyResult" role="status"></output>
</form></details>
<details><summary>Firmware update</summary>
<form id="upgrade" autocomplete="off">
<p>Park first and keep power on. Monitoring pauses during the update. Choose a trusted Uno R4 TPMS sketch binary.</p>
<label>Firmware (.bin)<input type="file" id="binary" accept=".bin" required></label>
<label>WiFi / admin password<input id="admin" type="password" maxlength="63" autocomplete="off" required></label>
<button id="install">Upload and install</button>
<output id="result" role="status"></output></form></details>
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
 else msg.textContent=r.status===403?'Check the WiFi / admin password.':r.status===500?'Storage check failed. Settings were not applied.':'Check all four addresses and the password length.';
 }catch(e){msg.textContent='Save unconfirmed. Reload to check the stored addresses.'}
 finally{$('#key').value='';save.disabled=false;fields.forEach(f=>f.readOnly=false)}
};
let busy=false;
$('#passwordForm').onsubmit=async e=>{
 e.preventDefault();
 if(busy)return;
 const old=$('#currentKey').value,next=$('#newKey').value,out=$('#keyResult');
 if(next!==$('#repeatKey').value){out.textContent='New passwords do not match.';return}
 if(!/^[!-~]{8,63}$/.test(next)||next.includes(',')||next===old){
 out.textContent='Choose a different password with 8-63 printable ASCII characters and no spaces or commas.';return}
 if(!confirm('Restart the monitor and disconnect all WiFi devices?'))return;
 busy=true;save.disabled=true;$('#changeKey').disabled=true;$('#install').disabled=true;
 try{
 const r=await fetch('/password',{method:'POST',headers:{'X-TPMS-Edit':'1'},body:old+'\n'+next,signal:AbortSignal.timeout(7000)});
 if(r.ok){
 out.textContent='Saved. Reconnect with your new password and reload 192.168.4.1. Forget the saved network if needed.';
 $('#live').textContent='Restarting';$('main').textContent='';$('footer').textContent='Waiting for reconnection';
 return;
 }
 out.textContent=r.status===403?'Incorrect current password.':r.status===500?'Storage check failed. Password not changed.':'Invalid password. Check your entries.';
 }catch(err){out.textContent='Change unconfirmed. Check whether WiFi restarted before retrying.'}
 finally{$('#passwordForm').reset()}
 busy=false;save.disabled=!loaded;$('#changeKey').disabled=false;$('#install').disabled=false;
};
$('#upgrade').onsubmit=async e=>{
 e.preventDefault();
 if(busy)return;
 const file=$('#binary').files[0],out=$('#result');
 if(!file||!file.name.toLowerCase().endsWith('.bin')||file.size<16384||file.size>262144){
 out.textContent='Select an exported TPMS .bin file.';return}
 if(!confirm('Install '+file.name+' and restart the monitor? Keep power connected.'))return;
 busy=true;$('#install').disabled=true;save.disabled=true;
 $('#live').textContent='Maintenance';$('main').textContent='';$('footer').textContent='Monitoring paused';
 try{
 const bytes=new Uint8Array(await file.arrayBuffer());
 if(!new TextDecoder('latin1').decode(bytes).includes('TPMS-UNOR4WIFI-RA4M1-v1'))throw Error('Select a compatible dashboard-update TPMS build.');
 let crc=0xffffffff;
 for(const b of bytes){crc^=b;for(let i=0;i<8;i++)crc=(crc>>>1)^((crc&1)?0xedb88320:0)}
 out.textContent='Pausing Bluetooth before upload...';
 const key=$('#admin').value;
 const prep=await fetch('/firmware/prepare',{method:'POST',headers:{'X-TPMS-Key':key},signal:AbortSignal.timeout(8000)});
 if(prep.status!==204)throw Error(prep.status===403?'Incorrect WiFi / admin password.':'Could not pause Bluetooth. Upload cancelled.');
 out.textContent='Bluetooth paused. Uploading and checking firmware. Keep power on.';
 const r=await fetch('/firmware',{method:'POST',headers:{'X-TPMS-Key':key,'X-TPMS-CRC':((~crc)>>>0).toString(16).padStart(8,'0')},body:bytes,signal:AbortSignal.timeout(240000)});
 if(r.status!==202)throw Error(r.status===403?'Incorrect WiFi / admin password.':r.status===422?'Verification failed. Check the file and bridge firmware.':'Upload rejected ('+r.status+').');
 out.textContent='File verified. Installing now. Keep power on, then reconnect to WiFi and reload after restart.';
 }catch(err){
 out.textContent=err.name==='Error'?err.message:'Connection lost. Installation unconfirmed. Keep power on and check the board before retrying.';
 busy=false;$('#install').disabled=false;save.disabled=false;
 }finally{$('#admin').value=''}
};
async function refresh(){
if(busy){setTimeout(refresh,2000);return}
try{
const r=await fetch('/api',{signal:AbortSignal.timeout(3500),cache:'no-store'}),d=await r.json();
if(busy){setTimeout(refresh,2000);return}
if(!loaded){
 fields.forEach((f,i)=>{f.value=d.addresses[i];f.readOnly=!d.editable});
 save.disabled=!d.editable;$('#key').disabled=!d.editable;
 msg.textContent=d.editable?'Use AA:BB:CC:DD:EE:FF. Save only while parked.':'Editing disabled. Set TPMS_PASSWORD in Secrets.h.';
 loaded=true;
}
$('main').innerHTML=d.tires.map((t,i)=>{
const ok=['LOW','OK'].includes(t.state);
return '<article><section>'+names[i]+' <b class="'+t.state+'">'+t.state+'</b></section><p><strong>'+(ok?(t.psi10/10).toFixed(1):'--')+'</strong> psi<br>'+(ok?(t.f10/10).toFixed(1):'--')+' &deg;F</p><small>'+(t.count?t.age+'s ago':'No reading')+'<br>'+t.count+' packets / '+t.bad+' rejected</small></article>'
}).join('');
$('footer').innerHTML='A0 '+(d.mv[0]/1000).toFixed(2)+' V &nbsp; A1 '+(d.mv[1]/1000).toFixed(2)+' V<br>BLE '+(d.ble?'scanning':d.stage===2?'scan paused or retrying':d.stage===1?'initialization failed':'starting')+' &middot; CAN '+(d.can?'initialized':'offline')+' &middot; Watchdog '+(d.wdt?'on':'off')+'<br>CAN writes failed '+d.errors+' / dropped '+d.drops+' / starts '+d.starts;
$('#live').textContent='Live / 2s';
}catch(e){$('#live').textContent='Offline';$('main').textContent='';$('footer').textContent='Connection lost. Readings unavailable.'}
setTimeout(refresh,2000)}
refresh()
</script>)PAGE";
