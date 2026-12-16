const fs = require('fs'), vm = require('vm'), assert = require('assert');
const html = fs.readFileSync('src/PTP/Master/main/settings.html', 'utf8');
const nodes = Object.fromEntries([...html.matchAll(/id="([^"]+)"/g)].map(m =>
  [m[1], {value:'', textContent:'', dataset:{}, disabled:false, handlers:{},
    addEventListener(event, fn) { this.handlers[event] = fn; }}]));
const defaults = {hostname:'time-server', network_mode:0, ip:'192.168.1.27',
  netmask:'255.255.255.0', gateway:'192.168.1.1', udp:1, domain:0,
  priority1:128, priority2:128, sync_log:0, announce_log:1, nvs_ready:true, survey:'Survey complete'};
let calls = [], fail = false, confirm = true;
const ctx = vm.createContext({document:{getElementById(id){assert(nodes[id], id);return nodes[id];}},
  location:{href:''}, setInterval:()=>1, confirm:()=>confirm, fetch:async (url, options)=>{
    calls.push({url, options});
    return {ok:!fail, text:async ()=>'NVS write failed', json:async ()=>defaults};
  }});
const script = html.match(/<script>([\s\S]*?)<\/script>/)[1];
vm.runInContext(script.replace(/\nload\(\);/, ''), ctx);
(async ()=>{
  await vm.runInContext('load()', ctx);
  assert.equal(nodes.hostname.value, 'time-server');
  assert.equal(nodes.settingsFields.disabled, false);
  const submit = ()=>nodes.settingsForm.handlers.submit({preventDefault(){}});
  nodes.sync_log.value = '2'; nodes.announce_log.value = '1';
  const before = calls.length;
  await submit(); assert.equal(calls.length, before, 'invalid cadence never posted');
  nodes.sync_log.value = '-3'; nodes.announce_log.value = '0'; nodes.domain.value = '24';
  await submit();
  const saved = JSON.parse(calls.at(-1).options.body);
  assert.equal(saved.sync_log, -3); assert.equal(saved.domain, 24);
  assert.equal(calls.at(-1).options.headers['Content-Type'], 'application/json');
  assert(nodes.message.textContent.includes('saved to NVS'));
  fail = true; await submit();
  assert.equal(nodes.message.dataset.error, true); assert.equal(nodes.save.disabled, false);
  fail = false; confirm = false;
  const count = calls.length; await nodes.clearSeed.handlers.click();
  assert.equal(calls.length, count, 'cancelled seed deletion never posted');
  confirm = true; await nodes.clearSeed.handlers.click();
  assert.equal(JSON.parse(calls.at(-1).options.body).action, 'clear_seed_reboot');
  assert.equal(nodes.settingsFields.disabled, true);
  fail = true; await nodes.reboot.handlers.click();
  assert.equal(nodes.settingsFields.disabled, false, 'failed action allows retry');
  nodes.statusTab.handlers.click(); assert.equal(ctx.location.href, '/#overview');
  nodes.systemTab.handlers.click(); assert.equal(ctx.location.href, '/#system');
  assert(html.includes('id="settingsTab" aria-pressed="true" aria-current="page"'));
  assert(html.includes('.tabs button[aria-pressed="true"]'));
  console.log('PASS: settings load/save, rate validation, failures, confirmation and seed/reboot actions');
})().catch(e=>{console.error(e);process.exitCode=1;});
