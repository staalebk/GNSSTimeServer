const fs=require('fs'),vm=require('vm'),assert=require('assert');
const html=fs.readFileSync('src/PTP/Master/main/index.html','utf8');
const ids=[...html.matchAll(/id="([^"]+)"/g)].map(m=>m[1]);
assert.equal(new Set(ids).size,ids.length,'unique IDs');
const nodes={};
function element(){return {textContent:'',style:{},classList:{add(){},remove(){}},addEventListener(){},setAttribute(){},appendChild(v){this.firstChild ||=v;},replaceChildren(){this.firstChild=null;},getContext(){return new Proxy({}, {get:()=>()=>{}});}};}
ids.forEach(id=>nodes[id]=element());
let js=html.match(/<script>([\s\S]*?)<\/script>/)[1].replace('" SP_STR(HEALTH_POLL_INTERVAL_MS) "','1000');
js=js.replace(/\npoll\(\);\nsetInterval\(poll, 5000\);/,'');
let monotonicMs = 100;
const ctx=vm.createContext({performance:{now:()=>monotonicMs},document:{getElementById:id=>{assert(nodes[id],id);return nodes[id];},createElement:element},console,setInterval:()=>1,clearInterval(){},fetch:async()=>({ok:true,json:async()=>({})})});
vm.runInContext(js,ctx);
vm.runInContext(`renderReference({signal_age_ms:100,gsv_bands:[{system:'GPS',signal_id:8,messages:42,age_ms:100,visible:12,with_signal:9,cn0_min:25,cn0_avg:35,cn0_max:45}]})`,ctx);
assert.equal(nodes.bandBody.firstChild.firstChild.textContent,'GPS L5 Q (8)');
vm.runInContext(`renderReference({gsv_bands:[{system:'BeiDou',signal_id:11,messages:42,age_ms:15000}]})`,ctx);
assert.equal(nodes.bandBody.firstChild.firstChild.textContent,'BeiDou B2I (B)');
assert.equal(vm.runInContext('signalStrengthClass(null)',ctx),'signal-none');
assert.equal(vm.runInContext('signalStrengthClass(-1)',ctx),'signal-none');
assert.equal(vm.runInContext('signalStrengthClass(0)',ctx),'signal-weak');
assert.equal(vm.runInContext('signalStrengthClass(24)',ctx),'signal-weak');
assert.equal(vm.runInContext('signalStrengthClass(25)',ctx),'signal-fair');
assert.equal(vm.runInContext('signalStrengthClass(34)',ctx),'signal-fair');
assert.equal(vm.runInContext('signalStrengthClass(35)',ctx),'signal-good');
vm.runInContext('render({tasks:[]})',ctx);
assert.equal(nodes.clockUtc.textContent,'--:--:--.-');
vm.runInContext(`render({gnss_fix:true,clock_utc_ms:1792584000123,gnss_epoch:1792584000,tai_offset:37,signal_age_ms:100,used_age_ms:100,satellites_used:4,satellites_visible:8,satellites:[{system:'GPS',prn:1,elevation:45,azimuth:180,cn0:40}],tasks:[]},25);showPanel(true);`,ctx);
assert.equal(nodes.statusPanel.hidden,true);
assert.equal(nodes.systemPanel.hidden,false);
assert.equal(nodes.satSummary.textContent,'4 used / 8 in view / 1 with signal');
assert(nodes.clockDate.textContent.includes('UTC'));
assert(nodes.clockUtc.textContent.endsWith('.1'), 'fraction and latency correction');
monotonicMs += 1234;
vm.runInContext('tickClock()',ctx);
assert.equal(nodes.clockUtc.textContent,new Date(1792584000123+25+1234).toISOString().slice(11,21),'clock advances without polling');
// Verify date rollover and expiry using monotonic elapsed time.
vm.runInContext(`renderReference({clock_utc_ms:Date.parse('2026-10-21T23:59:59.900Z')})`,ctx);
monotonicMs += 200;
vm.runInContext('tickClock()',ctx);
assert.equal(nodes.clockUtc.textContent,'00:00:00.1');
assert(nodes.clockDate.textContent.startsWith('2026-10-22'));
monotonicMs += 15000;
vm.runInContext('tickClock()',ctx);
assert.equal(nodes.clockUtc.textContent,'--:--:--.-');
vm.runInContext('render({gnss_fix:false,signal_age_ms:15000,used_age_ms:15000,tasks:[]});showPanel(false);',ctx);
assert.equal(nodes.clockUtc.textContent,'--:--:--.-');
assert.equal(nodes.satSummary.textContent,'— used / — in view / — with signal');
assert.equal(nodes.systemPanel.hidden,true);
console.log('PASS: JavaScript syntax, all render IDs, missing/live/stale data, satellite rendering, panel switching');

vm.runInContext('renderHistory({ranges:[{step_s:1,samples:[null,[0,-100,-90],[4,-120,-80]]},{step_s:5,samples:[[2,10,10]]},{step_s:900,samples:[null]}]})',ctx);
assert(nodes.historyStatus0.innerHTML.includes('#bd93f9'),'worst status color');
assert(nodes.historyFreq0.innerHTML.includes('-120 ppb'),'frequency minimum');
assert(nodes.historyFreq0.innerHTML.includes('-80 ppb'),'frequency maximum');
assert(!nodes.historyFreq2.innerHTML.includes('NaN'),'empty history');
console.log('PASS: history gaps, severity colors, frequency extremes and empty range');

vm.runInContext('renderHistory({ranges:[{step_s:1,samples:[[1,null,null],[0,-51200,-51190],[0,-51195,null]]},{step_s:5,samples:[[1,null,null],[0,-51200,-51190]]},{step_s:900,samples:[[1,null,null]]}]})',ctx);
for (const r of [0,1]) {
  assert(nodes['historyFreq'+r].innerHTML.includes('-51190 ppb'),'masked frequency excluded from upper axis');
  assert.equal((nodes['historyFreq'+r].innerHTML.match(/<rect /g)||[]).length,1,'masked frequency is a gap');
}
assert(nodes.historyStatus0.innerHTML.includes('frequency unavailable'),'masked status remains visible');
assert(!nodes.historyFreq2.innerHTML.includes('<rect '),'entirely masked frequency stays empty');
vm.runInContext('renderHistory({ranges:[{step_s:1,samples:[[0,0,0]]}]})',ctx);
assert(nodes.historyFreq0.innerHTML.includes('0 to 0 ppb'),'genuine zero adjustment retained');
console.log('PASS: masked frequency gaps, axis limits, status and genuine zero');

vm.runInContext('renderHistory({ranges:[{step_s:1,samples:[null,[0,null,null,12,18,5,8,20,48,34.5],[0,0,0,null,null,0,0,null,null,null]]},{step_s:5,samples:[null]},{step_s:900,samples:[null]}]})',ctx);
assert(nodes.historySats0.innerHTML.includes('In view: 12 to 18'),'visible range');
assert(nodes.historySats0.innerHTML.includes('In use: 0 to 0'),'zero in use retained');
assert(nodes.historySignal0.innerHTML.includes('average 34.5'),'signal average');
assert(!nodes.historySignal1.innerHTML.includes('NaN'),'empty GNSS range');
assert(!html.includes(' ? ' + '<span'),'no damaged legend separators');
assert(!html.includes('minimum?maximum'),'no damaged range separator');
console.log('PASS: GNSS ranges, zero counts, signal average, missing data and separators');

vm.runInContext(`renderReference({gnss_fix:true,navigation:{gga_age_ms:100,gsa_age_ms:100,latitude:0,longitude:0,altitude_m:-2.5,fix_type:3,fix_quality:1,pdop:1.2,hdop:0,vdop:1.1},survey:{state:'Surveying',elapsed_s:61,duration_s:900,hacc_m:0,accuracy_age_ms:100}})`,ctx);
assert(nodes.navPosition.textContent.includes('0.000000'),'equator and prime meridian retained');
assert.equal(nodes.navPosition.textContent,'0.000000\u00b0 / 0.000000\u00b0','both coordinates have degree units');
assert(nodes.navAltitude.textContent.includes('-2.50 m'),'negative altitude retained');
assert.equal(nodes.navDop.textContent,'1.20 / 0.00 / 1.10','DOP includes valid zero');
assert.equal(nodes.navFix.textContent,'3D / Autonomous');
assert.equal(nodes.surveyElapsed.textContent,'1m 1s / 15m');
assert.equal(nodes.surveyAccuracy.textContent,'0.000 m');
vm.runInContext(`renderReference({navigation:{gga_age_ms:10000,gsa_age_ms:10000,latitude:60,longitude:10,altitude_m:99,fix_type:3,fix_quality:1,pdop:2,hdop:1,vdop:2},survey:{state:'Surveying',hacc_m:1,accuracy_age_ms:11000}})`,ctx);
assert.equal(nodes.navPosition.textContent,'\u2014','stale position hidden');
assert.equal(nodes.navDop.textContent,'\u2014 / \u2014 / \u2014','stale DOP hidden');
assert.equal(nodes.surveyAccuracy.textContent,'\u2014','stale active survey accuracy hidden');
vm.runInContext(`renderReference({survey:{state:'Monitoring complete',hacc_m:1.25,accuracy_age_ms:20000}})`,ctx);
assert.equal(nodes.surveyAccuracy.textContent,'1.250 m (last report)');
assert(nodes.surveyNote.textContent.includes('does not independently confirm'),'completion not represented as fixed timing confirmation');
assert(html.includes('s.used === true'),'per-satellite usage is explicit, not inferred from signal');
console.log('PASS: navigation freshness, coordinates, altitude, DOP and survey states');

// Announce fields must preserve wire codes and handle unsent/unknown quality.
vm.runInContext('render({announce_sent:true,clock_class:7,clock_accuracy:0x22,ptp_udp_ipv4:true,tasks:[]})',ctx);
assert.equal(nodes.v_class.textContent,7);
assert.equal(nodes.v_accuracy.textContent,'\u2264 250 ns');
assert(nodes.ptpTransport.textContent.includes('UDP/IPv4'));
assert.equal(nodes.v_mcast.textContent,'224.0.1.129');
vm.runInContext('render({announce_sent:true,clock_class:248,clock_accuracy:0xfe,ptp_udp_ipv4:false,tasks:[]})',ctx);
assert.equal(nodes.v_accuracy.textContent,'Unknown');
assert.equal(nodes.v_mcast.textContent,'01:1B:19:00:00:00');
vm.runInContext('render({announce_sent:false,tasks:[]})',ctx);
assert.equal(nodes.v_class.textContent,'\u2014');
assert.equal(nodes.v_accuracy.textContent,'\u2014');
console.log('PASS: announced class/accuracy, unknown and unsent quality, UDP and Ethernet transport');

let firmwareReloads = 0;
ctx.location = {reload(){firmwareReloads++;}};
assert.equal(vm.runInContext('firmwareChanged({})',ctx),false);
assert.equal(vm.runInContext("firmwareChanged({elf_sha:'a'.repeat(64)})",ctx),false);
assert.equal(vm.runInContext("firmwareChanged({elf_sha:'a'.repeat(64)})",ctx),false);
assert.equal(vm.runInContext("firmwareChanged({elf_sha:'invalid'})",ctx),false);
assert.equal(firmwareReloads,0);
assert.equal(vm.runInContext("firmwareChanged({elf_sha:'b'.repeat(64)})",ctx),true);
assert.equal(vm.runInContext("firmwareChanged({elf_sha:'b'.repeat(64)})",ctx),true);
assert.equal(firmwareReloads,1);
console.log('PASS: firmware changes reload once; same firmware and missing IDs do not reload');

vm.runInContext('renderHistory({ranges:[{step_s:1,samples:[[0,-52100,-52000]]}]})',ctx);
assert.equal(nodes.historyFreqRange0.textContent,'Range: 100 ppb');
vm.runInContext('renderHistory({ranges:[{step_s:1,samples:[[0,0,0]]}]})',ctx);
assert.equal(nodes.historyFreqRange0.textContent,'Range: 0 ppb');
vm.runInContext('renderHistory({ranges:[{step_s:1,samples:[null]}]})',ctx);
assert.equal(nodes.historyFreqRange0.textContent,'Range: ?');
console.log('PASS: ppb range labels for negative values, flat data and missing data');

vm.runInContext("renderReference({antenna:{state:'OK',age_ms:200}})",ctx);
assert(nodes.antennaStatus.textContent.includes('Antenna: OK'));
assert.equal(nodes.antennaStatus.style.color,'var(--ok)');
vm.runInContext("renderReference({antenna:{state:'Short circuit',age_ms:200}})",ctx);
assert.equal(nodes.antennaStatus.style.color,'var(--err)');
vm.runInContext("renderReference({antenna:{state:'OK',age_ms:12000}})",ctx);
assert(nodes.antennaStatus.textContent.includes('(stale)'));
vm.runInContext("renderReference({})",ctx);
assert.equal(nodes.antennaStatus.textContent,'Antenna: no status reported');
console.log('PASS: antenna OK, fault, stale and unavailable states');
