import test from 'node:test';import assert from 'node:assert/strict';import fs from 'node:fs';
const source=fs.readFileSync(new URL('qualification_browser.mjs',import.meta.url),'utf8');
const helper=source.slice(source.indexOf('let parkOperation='),source.indexOf('let page,result='));
const rig=()=>new Function(helper+';return checkParkOperation;')();
const feedback=(phase,generation=2,original=100,extra={})=>({stamp:{session_epoch:'s'},original_ns:String(original),lifecycle:{phase,operation_generation:generation,reason:'park_authority_or_health_lost'},...extra});
const row=(packets,phase='parking')=>({original_ns:'1234',phase,state:{stamp:{session_epoch:'s'}},http:{rows:packets.map(d=>({kind:'feedback-receipt',clientAdmitted:true,bytes:Buffer.from(JSON.stringify(d)).toString('base64')}))}});
test('finite parking and successful completion keep the full original workload and bounds',()=>{
 const check=rig();check(row([feedback('parking')],'park_gesture'));check(row([feedback('parking',2,110),feedback('parked_disabled',3,120)]));
 assert.match(source,/await pump\(32000\);await mark\('motion_end'\)/);
 assert.match(source,/await pump\(20000,r=>r.state.feedback\?\.label==='Parked'\)/);
 assert.match(source,/written>64\*1024\*\*2/);
});
test('terminal real-owner generation advance reports exact failure instead of waiting',()=>{
 const check=rig();check(row([feedback('parking')],'park_gesture'));
 assert.throws(()=>check(row([feedback('supported_hold',3,120)])),e=>e.park_failure.original_ns==='1234'&&e.park_failure.feedback_original_ns==='120'&&e.park_failure.admission_generation===2&&e.park_failure.operation_generation===3&&e.park_failure.reason==='park_authority_or_health_lost');
});
test('admission and abort in the same drained snapshot are not missed',()=>{
 assert.throws(()=>rig()(row([feedback('parking'),feedback('supported_hold',3,120)])),/park_operation_aborted/);
});
for(const variant of ['not-admitted','old-original','other-session','same-generation','before-admission','other-phase'])test('ignore unrelated evidence '+variant,()=>{
 const check=rig();if(variant!=='before-admission')check(row([feedback('parking')],'park_gesture'));
 const packet=feedback('supported_hold',variant==='same-generation'?2:3,variant==='old-original'?99:120,variant==='other-session'?{stamp:{session_epoch:'other'}}:{});
 const r=row([packet],variant==='other-phase'?'moving_stop':'parking');if(variant==='not-admitted')r.http.rows[0].clientAdmitted=false;
 assert.doesNotThrow(()=>check(r));
});
test('the exact original snapshot is written before either failure guard',()=>{
 assert.match(source,/write\(r\);checkCourseAuthority\(r\);checkParkOperation\(r\);return r/);
 assert.match(source,/e.park_failure\?\{park_failure:e.park_failure\}/);
});
