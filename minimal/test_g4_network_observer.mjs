import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import vm from 'node:vm';
import crypto from 'node:crypto';
import {fileURLToPath} from 'node:url';
import {observerBindings,G4NetworkObserver,loadG4Playwright} from './g4_network_observer.mjs';
const HERE=path.dirname(fileURLToPath(import.meta.url)),ENTRY=path.join(HERE,'../neck-follow/candidate/operator/preview/node_modules/playwright/index.mjs');
const hash=x=>crypto.createHash('sha256').update(x).digest('hex');
const hook='this._sessions.set(session, sessionInfo);\n        await Promise.all([\n          session.send("Network.enable"),';
function fixture(source='"use strict";\nclass Example { async add(session,sessionInfo){'+hook+'\n]);}}'){
 const root=fs.mkdtempSync(path.join(os.tmpdir(),'g4-network-')),entry=path.join(root,'playwright/index.mjs'),core=path.join(root,'playwright-core/lib/coreBundle.js');
 fs.mkdirSync(path.dirname(entry),{recursive:true});fs.mkdirSync(path.dirname(core),{recursive:true});fs.writeFileSync(entry,'fixture');fs.writeFileSync(core,source);fs.writeFileSync(path.join(root,'playwright-core/index.mjs'),'bridge fixture');
 const manifestPath=path.join(root,'manifest.json');const files=[['playwright/index.mjs','fixture'],['playwright-core/index.mjs','bridge fixture'],['playwright-core/lib/coreBundle.js',source]].map(([relative,raw])=>({relative,sha256:hash(raw)}));
 fs.writeFileSync(manifestPath,JSON.stringify({schema:'g4-playwright-network-intervention-dependencies-v1',files}));
 const old=()=>{},moduleSystem={_extensions:{'.js':old}},record={};
 const importer=async()=>{const module={_compile(text,file){record.compiled=text;record.capture=this.__teleopG4CaptureNetworkSession;record.file=file;}};record.module=module;moduleSystem._extensions['.js'](module,core);return {chromium:{launch:'fixture'}};};
 return {root,entry,core,manifestPath,old,moduleSystem,record,importer,options:{manifestPath,moduleSystem,importer,cache:{}},close:()=>fs.rmSync(root,{recursive:true,force:true})};
}
function policy({target='owned',actual=target,type='page',reject,detachReject=false}={}){
 const calls=[],owner={async send(method,args){calls.push(method);assert.deepEqual(args,{});if(reject===method)throw Error('refused:'+method);return {targetInfo:{type,targetId:target}};}};
 let detached=0;const witness={async send(){return {targetInfo:{type:'page',targetId:actual}};},async detach(){detached++;if(detachReject)throw Error('detach refused');}};
 const page={context:()=>({newCDPSession:async()=>witness})},p=new G4NetworkObserver({files:[]});p.loaded('compiled');
 return {p,page,calls,owner,detached:()=>detached};
}
test('actual dependency closure pins entry, core, helper and transitive bytes',()=>{const b=observerBindings(ENTRY);assert.equal(b.files.length,9);assert.ok(b.files.some(x=>x.path.endsWith('utilsBundle.js')));assert.match(b.helper.sha256,/^[a-f0-9]{64}$/);});
for(const reason of ['hash','duplicate','escape','missing_core','missing_esm','excess'])test('dependency guard rejects '+reason,()=>{
 const f=fixture();try{const m=JSON.parse(fs.readFileSync(f.manifestPath));if(reason==='hash')m.files[0].sha256='0'.repeat(64);if(reason==='duplicate')m.files.push(m.files[0]);if(reason==='escape')m.files[0].relative='../escape';if(reason==='missing_core')m.files.pop();if(reason==='missing_esm')m.files=m.files.filter(row=>row.relative!=='playwright-core/index.mjs');if(reason==='excess')m.files=Array(17).fill(m.files[0]);fs.writeFileSync(f.manifestPath,JSON.stringify(m));assert.throws(()=>observerBindings(f.entry,f.manifestPath));}finally{f.close();}
});
test('loader restores after exact one private compilation, preserves strict mode and leaves no module property',async()=>{const f=fixture();try{const r=await loadG4Playwright(f.entry,f.options);assert.equal(f.moduleSystem._extensions['.js'],f.old);assert.equal(f.record.module.__teleopG4CaptureNetworkSession,undefined);assert.ok(f.record.compiled.startsWith('"use strict";\n'));assert.ok(f.record.compiled.includes('__teleopG4CaptureNetworkSession(session)'));assert.equal(r.observer.status().captures,0);r.observer.close();}finally{f.close();}});
test('the exact final bytes read for compilation must still match their dependency pin',async()=>{const f=fixture(),read=fs.readFileSync;try{fs.readFileSync=(file,encoding)=>{const value=read(file,encoding);return file===f.core&&encoding==='utf8'?value.replace('class Example','class Changed'):value;};await assert.rejects(loadG4Playwright(f.entry,f.options),/compiled_dependency_hash_changed/);assert.equal(f.moduleSystem._extensions['.js'],f.old);}finally{fs.readFileSync=read;f.close();}});
for(const reason of ['import_error','compile_error','not_compiled','duplicate_load','no_chromium','loader_changed','cached'])test('loader/source failure restores original: '+reason,async()=>{
 const f=fixture();try{
  const real=f.options.importer;
  if(reason==='import_error')f.options.importer=async()=>{throw Error('import refused');};
  if(reason==='compile_error')f.options.importer=async()=>f.moduleSystem._extensions['.js']({_compile(){throw Error('compile refused');}},f.core);
  if(reason==='not_compiled')f.options.importer=async()=>({chromium:{}});
  if(reason==='duplicate_load')f.options.importer=async()=>{await real();return real();};
  if(reason==='no_chromium')f.options.importer=async()=>{await real();return {};};
  if(reason==='loader_changed')f.options.importer=async()=>{const r=await real();f.moduleSystem._extensions['.js']=()=>{};return r;};
  if(reason==='cached')f.options.cache={[f.core]:{}};
  await assert.rejects(loadG4Playwright(f.entry,f.options));assert.equal(f.moduleSystem._extensions['.js'],f.old);assert.equal(f.record.module?.__teleopG4CaptureNetworkSession,undefined);
 }finally{f.close();}
});
for(const source of ['no hook',hook+'\n'+hook,hook+' __teleopG4CaptureNetworkSession'])test('unreviewed hook shape fails before loader mutation '+hash(source).slice(0,6),async()=>{const f=fixture(source);try{await assert.rejects(loadG4Playwright(f.entry,f.options),/unique_reviewed_hook/);assert.equal(f.moduleSystem._extensions['.js'],f.old);}finally{f.close();}});
test('one exact page session disables once, detaches witness, and closes bounded state',async()=>{const f=policy();f.p.capture(f.owner);const r=await f.p.disableAfterReady(f.page);assert.deepEqual(f.calls,['Target.getTargetInfo','Network.disable']);assert.equal(f.detached(),1);assert.equal(r.captures,1);assert.equal(r.receipt.target_id,'owned');f.p.assertActive();f.p.close();f.p.close();assert.equal(f.p.status().phase,'closed');assert.throws(()=>f.p.assertActive());});
test('no session fails before attaching an unrelated witness',async()=>{const f=policy();await assert.rejects(f.p.disableAfterReady(f.page),/one_initial_owning_session/);assert.equal(f.detached(),0);assert.equal(f.calls.length,0);});
for(const options of [{target:'a',actual:'b'},{type:'worker'},{target:''},{detachReject:true},{reject:'Target.getTargetInfo'},{reject:'Network.disable'}])test('explicit session/RPC failure '+JSON.stringify(options),async()=>{const f=policy(options);f.p.capture(f.owner);await assert.rejects(f.p.disableAfterReady(f.page));assert.equal(f.p.status().phase,'failed');assert.ok(f.p.status().error);assert.equal(f.p.status().receipt,null);assert.throws(()=>f.p.assertActive());});
test('second or late owning session fails explicitly without retaining its data',async()=>{for(const late of [false,true]){const f=policy();f.p.capture(f.owner);if(late)await f.p.disableAfterReady(f.page);assert.throws(()=>f.p.capture({send(){},huge:Buffer.alloc(10000)}),/multiple_owning_sessions/);assert.equal(f.p.status().captures,1);assert.throws(()=>f.p.assertActive());}});
test('repeated disable is explicit failure, no hidden retry',async()=>{const f=policy();f.p.capture(f.owner);await f.p.disableAfterReady(f.page);await assert.rejects(f.p.disableAfterReady(f.page));assert.equal(f.calls.filter(x=>x==='Network.disable').length,1);});

const preimage=JSON.parse(fs.readFileSync(path.join(HERE,'g4_network_observer_drain_preimage.json'),'utf8'));
assert.equal(preimage.origin_sha256,'ddcb49d58b1b7f603210689e35485db3b3c563474d031055d4c69e872857772e');
const before=preimage.source,after=fs.readFileSync(path.join(HERE,'g4_browser.mjs'),'utf8');
function observeSource(source){const start=source.indexOf('  const observe = async (terminal=false) => {'),end=source.indexOf('\n  const sleep = ',start);assert.ok(start>=0&&end>start);return source.slice(start,end).replace('const observe =','globalThis.observe =');}
test('G4 original drain body is byte-identical except the local active-policy assertion',()=>{assert.equal(observeSource(after).replace('    networkObserver.assertActive();\n',''),observeSource(before));assert.ok(after.indexOf('await networkObserver.disableAfterReady(page)')>after.indexOf('await page.waitForFunction'));assert.ok(after.indexOf('await networkObserver.disableAfterReady(page)')<after.indexOf('observedClientBundle=await page.evaluate'));});
async function drain(source,mutation={},active=true){
 const rows={clock:{start:0,end:1,dropped:0,rows:[{original_ns:'11'}]},session:{start:0,end:1,dropped:0,rows:[{kind:'original',observed_ns:'12'}]},http:{start:0,end:1,remaining:0,rows:[{kind:'ack-receipt',bytes:'AQID',received_ns:'13'}],counts:{historyDropped:0}},...mutation};
 const calls=[],app={nsNow:()=> '14',view:{proof:null,frame:{capture:()=>({original_ns:'10'})},interactionReceipt:{original:'unchanged'}},control:{snapshot:()=>({enabled:false})},frames:3,shown:{original:'shown'},session:{bootstrap:{translation_gain:2}},sessions:{original:'session'},errors:[],http:{drainHistory:()=>{calls.push('http');return rows.http;},snapshot:()=>({})},drainClockHistory:()=>{calls.push('clock');return rows.clock;},drainSessionEvents:()=>{calls.push('session');return rows.session;},drainFrameHistory:()=>({start:0,end:1,dropped:0,rows:[{original:'frame'}]}),drainFrameRequestHistory:()=>({start:0,end:1,dropped:0,rows:[{original:'request'}]})};
 const pageContext=vm.createContext({teleopCamera:app,qualification:{start:null,phase:'disabled',samples:[{source_ns:9n}],markers:[],bindings:[],draws:[{source_ns:8n}],captures:[{received_ns:7n}],errors:[]}}),writes=[];
 const context=vm.createContext({networkObserver:{assertActive(){if(!active)throw Error('policy inactive');}},memoryObserver:null,process,JSON,BigInt,expectedClockStart:0,expectedSessionStart:0,expectedHttpStart:0,rolling:false,originalMotionMarkers:new Map(),page:{evaluate:async(fn,arg)=>vm.runInContext('('+fn.toString()+')('+JSON.stringify(arg)+')',pageContext)},writeOriginal:async row=>writes.push(JSON.stringify(row)),retainMotionMarkers(){},absorbHttp(){}});
 vm.runInContext(observeSource(source),context);await context.observe();return {writes,calls};
}
test('original ACK/clock/frame/input payloads and drain order match the preserved preimage',async()=>{assert.deepEqual(await drain(after),await drain(before));});
for(const mutation of [{clock:{start:2,end:2,dropped:0,rows:[]}},{session:{start:0,end:0,dropped:1,rows:[]}},{http:{start:0,end:0,remaining:1,rows:[],counts:{historyDropped:0}}}])test('original drain corruption remains rejected '+JSON.stringify(mutation),async()=>{const key=Object.keys(mutation)[0],reason=new RegExp((key==='session'?'session_event':key)+'_original_drain_sequence_or_loss');await assert.rejects(drain(before,mutation),reason);await assert.rejects(drain(after,mutation),reason);});
test('invalid observer state prevents a drain before any original is mutated',async()=>{await assert.rejects(drain(after,{},false),/policy inactive/);});
