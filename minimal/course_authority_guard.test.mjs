import test from 'node:test';import assert from 'node:assert/strict';import fs from 'node:fs';
const source=fs.readFileSync(new URL('qualification_browser.mjs',import.meta.url),'utf8');
const helper=source.slice(source.indexOf('let courseAuthorityEstablished='),source.indexOf('let page,result='));
const rig=()=>new Function(helper+';return {establish:()=>courseAuthorityEstablished=true,check:checkCourseAuthority};')();
const row=(phase='course')=>({original_ns:'123456789',phase,state:{enabled:true,calibrated:true,granted:['left','right'],feedback:{label:'Holding'}}});
test('successful course retains full32000ms completion and existing snapshot before guard',()=>{
 const r=rig();r.establish();for(const label of ['Holding','Stopping','Fault']){const x=row();x.state.feedback.label=label;assert.doesNotThrow(()=>r.check(x));}
 assert.match(source,/await pump\(32000\);await mark\('motion_end'\)/);assert.match(source,/write\(r\);checkCourseAuthority\(r\);checkParkOperation\(r\);return r/);
 assert.match(source,/const acquired=await acquire\(\)/);assert.doesNotMatch(source,/const acquired=await observe\(\)/);
});
for(const field of ['enabled','calibrated','left','right'])test('established course loss '+field+' keeps exact original snapshot',()=>{
 const r=rig();r.establish();const x=row();if(['left','right'].includes(field))x.state.granted=x.state.granted.filter(s=>s!==field);else x.state[field]=false;
 assert.throws(()=>r.check(x),e=>e.course_failure.original_ns===x.original_ns&&e.course_failure.phase==='course'&&e.course_failure.missing.includes(['left','right'].includes(field)?'grant:'+field:field));
});
for(const phase of ['acquire','release','park_gesture','parking','moving_stop','stop','stopped'])test('intentional authority loss outside course '+phase,()=>{const r=rig();r.establish();const x=row(phase);x.state={enabled:false,calibrated:false,granted:[]};assert.doesNotThrow(()=>r.check(x));});
test('no course authority assertion before baseline and exact booleans required',()=>{const r=rig();const x=row();x.state.enabled=1;assert.doesNotThrow(()=>r.check(x));r.establish();assert.throws(()=>r.check(x),/enabled/);x.state.enabled=true;x.state.calibrated='true';assert.throws(()=>r.check(x),/calibrated/);});
