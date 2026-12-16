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
vm.runInContext(fs.readFileSync('src/PTP/Master/main/vendor/tz-lookup/tz.js','utf8'),ctx);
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

// Both clock faces use device UTC and the receiver's position, independent of
// the viewing computer's clock and default timezone.
function localSample(utc, latitude=59.9139, longitude=10.7522, extra={}) {
  const sample = {clock_utc_ms:Date.parse(utc),gnss_fix:true,
    navigation:{latitude,longitude,gga_age_ms:100,fix_quality:1},...extra};
  vm.runInContext(`renderReference(${JSON.stringify(sample)})`,ctx);
}
vm.runInContext('localTimezone = localFormatter = timezonePosition = null; timezoneError = null;',ctx);
localSample('2026-12-16T12:34:56.123Z',null,null);
assert.equal(nodes.clockUtc.textContent,'12:34:56.1');
assert.equal(nodes.clockLocal.textContent,'--:--:--.-');
assert(nodes.clockLocalDate.textContent.includes('Waiting for a valid GNSS position'));
localSample('2026-12-16T23:30:00.123Z');
assert.equal(nodes.clockUtc.textContent,'23:30:00.1');
assert.equal(nodes.clockLocal.textContent,'00:30:00.1');
assert.equal(nodes.clockLocalDate.textContent,'2026-12-17 · Europe/Oslo · UTC+01:00');
localSample('2026-07-16T12:00:00.123Z');
assert.equal(nodes.clockLocal.textContent,'14:00:00.1');
assert(nodes.clockLocalDate.textContent.endsWith('UTC+02:00'));
// DST transitions are driven by the displayed instant, without another position fix.
localSample('2026-03-29T00:59:59.900Z');
assert.equal(nodes.clockLocal.textContent,'01:59:59.9');
monotonicMs += 200;
vm.runInContext('tickClock()',ctx);
assert.equal(nodes.clockLocal.textContent,'03:00:00.1');
assert(nodes.clockLocalDate.textContent.endsWith('UTC+02:00'));
localSample('2026-10-25T00:59:59.900Z');
monotonicMs += 200;
vm.runInContext('tickClock()',ctx);
assert.equal(nodes.clockLocal.textContent,'02:00:00.1');
assert(nodes.clockLocalDate.textContent.endsWith('UTC+01:00'));
localSample('2026-12-16T02:00:00.123Z',40.7128,-74.006);
assert.equal(nodes.clockLocal.textContent,'21:00:00.1');
assert.equal(nodes.clockLocalDate.textContent,'2026-12-15 · America/New_York · UTC-05:00');
localSample('2026-12-16T12:00:00.123Z',27.7172,85.324);
assert.equal(nodes.clockLocal.textContent,'17:45:00.1');
assert(nodes.clockLocalDate.textContent.endsWith('UTC+05:45'));
localSample('2026-12-16T12:00:00.123Z',28.6139,77.209);
assert.equal(nodes.clockLocal.textContent,'17:30:00.1');
localSample('2026-12-16T12:00:00.123Z',-43.95,-176.55);
assert.equal(nodes.clockLocal.textContent,'01:45:00.1');
assert.equal(nodes.clockLocalDate.textContent,'2026-12-17 · Pacific/Chatham · UTC+13:45');
localSample('2026-12-16T12:00:00.123Z',-33.8688,151.2093);
assert.equal(nodes.clockLocal.textContent,'23:00:00.1');
localSample('2026-07-16T12:00:00.123Z',-33.8688,151.2093);
assert.equal(nodes.clockLocal.textContent,'22:00:00.1');
localSample('2026-12-16T12:00:00.123Z',0,0);
assert.equal(nodes.clockLocal.textContent,nodes.clockUtc.textContent,'zero coordinates are valid');
assert(nodes.clockLocalDate.textContent.endsWith('UTC+00:00'));
// Invalid, stale and no-fix observations cannot replace the last known timezone.
localSample('2026-12-16T12:00:00.123Z');
for (const navigation of [
  {latitude:40.7,longitude:-74,gga_age_ms:2501,fix_quality:1},
  {latitude:40.7,longitude:-74,gga_age_ms:100,fix_quality:0},
  {latitude:91,longitude:10,gga_age_ms:100,fix_quality:1},
  {latitude:60,longitude:181,gga_age_ms:100,fix_quality:1},
  {latitude:null,longitude:10,gga_age_ms:100,fix_quality:1},
  {latitude:40.7,longitude:-74,fix_quality:1}
]) {
  localSample('2026-12-16T12:00:00.123Z',0,0,{navigation});
  assert(nodes.clockLocalDate.textContent.includes('Europe/Oslo'));
  assert(nodes.timezoneNote.textContent.includes('last known GNSS position'));
}
localSample('2026-12-16T12:00:00.123Z',40.7,-74,{gnss_fix:false});
assert(nodes.clockLocalDate.textContent.includes('Europe/Oslo'));
monotonicMs += 15001;
vm.runInContext('tickClock()',ctx);
assert.equal(nodes.clockLocal.textContent,'--:--:--.-','stale device time expires both clocks');
assert.equal(nodes.clockUtc.textContent,'--:--:--.-');
// A missing lookup asset or unsupported IANA identifier must not stop UTC rendering.
const lookup = ctx.tzlookup;
ctx.tzlookup = undefined;
localSample('2026-12-16T12:00:00.123Z',40.7,-74);
assert.equal(nodes.clockUtc.textContent,'12:00:00.1');
assert.equal(nodes.clockLocal.textContent,'--:--:--.-');
assert.equal(nodes.clockLocalDate.textContent,'Timezone lookup unavailable');
ctx.tzlookup = () => 'Unsupported/Zone';
localSample('2026-12-16T12:00:00.123Z');
assert.equal(nodes.clockLocalDate.textContent,'Timezone lookup unavailable');
ctx.tzlookup = lookup;
localSample('2026-12-16T12:00:00.123Z');
assert.equal(nodes.clockLocal.textContent,'13:00:00.1','lookup recovers');
console.log('PASS: GNSS timezone lookup, both DST transitions, hemispheres, fractional offsets, date rollover, invalid/stale fixes and unavailable lookup');

// Preserve upstream BMCA reporting while rendering the optimized overview.
const upstreamConfig = {
  ptp:{domain:0,transport:'L2',two_step:true,announce_timeout_s:6,bmca_stability_threshold:3},
  servo:{avg_window:32}, hw:{pps_led_gpio:3,pps_led_on_ms:50,gnss_uart:1,gnss_baud:115200,display_screens:5,button_gpio:1},
  net:{dhcp_fallback_timeout_ms:30000}, mon:{heap_mon_interval_ms:60000}
};
const upstreamBmca = {
  local:{priority1:128,clock_class:6,accuracy:0x22,variance:0x1234,priority2:128},
  peer:{clock_id:'1122 3344 5566 7788',priority1:100,clock_class:6,accuracy:0x22,variance:0xffff,priority2:128,steps_removed:0},
  peer_better:true,decided_by:'priority1',candidate:{clock_id:'1122 3344 5566 7788',count:3},
  last_announce_rx_age_ms:1000,role_changes:1,
  events:[{t_ms:9000,to:'PASSIVE',reason:'better_announce',peer:'1122 3344 5566 7788',decided_by:'priority1'}]
};
ctx.upstreamFixture = {config:upstreamConfig,bmca:upstreamBmca,role:'PASSIVE',uptime_s:10,tasks:[]};
vm.runInContext('render(upstreamFixture)',ctx);
assert(nodes.bmcaBody.innerHTML.includes('priority1'));
assert(nodes.bmcaBody.innerHTML.includes('PASSIVE'));
assert(nodes.bmcaBody.innerHTML.includes('0x1234'),'BMCA variance reflects the actual dataset');
vm.runInContext('render({...upstreamFixture,role:"MASTER",bmca:{...upstreamFixture.bmca,peer:null,peer_better:null}})',ctx);
assert(nodes.bmcaBody.innerHTML.includes('no other grandmaster heard'));
console.log('PASS: upstream config and BMCA datasets remain usable with the optimized dashboard');
vm.runInContext('render({...upstreamFixture,heap_internal_total:512000,rtc_heap_total:null,tcm_heap_total:null,heap_leak:null,wdt:{state:"ok"},servo_state:"LOCKED"})',ctx);
assert.equal(nodes.v_ram.textContent,'500 KB');
assert.equal(nodes.v_rtcram.textContent,'Not heap-managed');
assert.equal(nodes.v_tcm.textContent,'Not heap-managed');
assert.equal(nodes.v_leak.textContent,'Waiting for baseline');
assert.equal(nodes.v_wdt.textContent,'ok');
assert.equal(nodes.v_ppsled.textContent,'blinking');
vm.runInContext('render({...upstreamFixture,heap_internal_total:0,rtc_heap_total:0,tcm_heap_total:0,heap_leak:0,wdt:{state:"heap_critical"}})',ctx);
assert.equal(nodes.v_ram.textContent,'0 KB');
assert.equal(nodes.v_rtcram.textContent,'0 KB');
assert.equal(nodes.v_leak.textContent,'+0 B');
assert.equal(nodes.v_wdt.textContent,'heap_critical');
console.log('PASS: upstream memory, watchdog and PPS reporting has no invented hardware defaults');
