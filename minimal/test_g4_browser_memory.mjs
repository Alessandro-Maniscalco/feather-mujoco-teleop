import test from 'node:test';
import assert from 'node:assert/strict';
import {EventEmitter} from 'node:events';
import fs from 'node:fs';
import vm from 'node:vm';
import {performance} from 'node:perf_hooks';
import {browserMemoryScalars,BrowserMemoryObserver,BrowserMemoryJournal,browserProcessIdentity} from './g4_browser_support.mjs';

const flush=async()=>{for(let i=0;i<50;i++)await Promise.resolve();};
const deferred=()=>{let resolve,reject;const promise=new Promise((a,b)=>{resolve=a;reject=b;});return {promise,resolve,reject};};
class Sink extends EventEmitter {
  constructor(){super();this.lines=[];this.hold=false;this.pending=null;}
  write(raw,callback){this.lines.push(Buffer.from(raw));if(this.hold)this.pending=callback;else callback();return !this.hold;}
  end(callback){callback();}
  destroy(){this.destroyed=true;}
}
function fixture({override={},journalOptions={}}={}) {
  const sink=new Sink(),journal=new BrowserMemoryJournal(sink,journalOptions);
  let clock=0n,active=0,maxActive=0;
  const calls=[],timers=new Map();let timerId=0;
  const data={
    'Target.getTargetInfo':{targetInfo:{targetId:'owned-target',type:'page',url:'must-not-save'}},
    'Browser.getVersion':{product:'Chromium/owned',protocolVersion:'1.3',revision:'pin',jsVersion:'V8',userAgent:'agent'},
    'SystemInfo.getProcessInfo':{processInfo:[{id:123,type:'renderer',cpuTime:1}]},
    'Runtime.getIsolateId':{id:'isolate-1'},
    'Runtime.getHeapUsage':{usedSize:10,totalSize:20,embedderHeapUsedSize:3,backingStorageSize:4},
    'Memory.getDOMCounters':{documents:1,nodes:3,jsEventListeners:2}};
  const send=async(method,args)=>{
    assert.deepEqual(args,{});calls.push(method);active++;maxActive=Math.max(active,maxActive);
    try{return await (method in override?override[method](data[method]):data[method]);}finally{active--;}
  };
  const observer=new BrowserMemoryObserver({browserSession:async()=>({send}),pageSession:async()=>({send}),journal,
    now:()=>clock,setTimer:(fn,ms)=>{assert.equal(ms,500);timers.set(++timerId,fn);return timerId;},
    clearTimer:id=>timers.delete(id)});
  return {sink,journal,observer,calls,data,timers,setClock:x=>{clock=BigInt(x);},
    maxActive:()=>maxActive,rows:()=>sink.lines.map(x=>JSON.parse(x)),
    expire:()=>{const [id,fn]=timers.entries().next().value;timers.delete(id);clock+=500000000n;fn();}};
}
test('scalar page read avoids all pixel/history getters and changes no arrays or authority',()=>{
  const p={samples:[1,2],draws:[1],captures:[1],markers:[],bindings:[],captureSeen:new Map([[1,{}]])};
  const app={nsNow:()=> '123',decoder:{offered:8,decoded:6,replaced:1,rejected:1},
    view:{atlasTexture:{image:{data:new Uint8Array(24),width:3,height:2}},
      renderer:{info:{memory:{geometries:2,textures:1},programs:[{}]}}},
    http:{snapshot:()=>({pendingActions:2,pendingPoses:1,historyDropped:0,historyDrained:9,stream:{pendingOffers:1,pendingBytes:20}})}};
  Object.defineProperty(app,'history',{get(){throw Error('history clone forbidden');}});
  app.control={snapshot(){throw Error('no control access');}};
  const sandbox={teleopCamera:app,qualification:p};vm.runInNewContext('globalThis.collect=('+browserMemoryScalars.toString()+')',sandbox);
  const row=sandbox.collect();assert.equal(row.atlas_bytes,24);assert.equal(row.samples,2);assert.equal(row.capture_seen,1);
  assert.equal(p.samples.length,2);assert.equal(p.captures.length,1);
  assert.ok(Object.values(row).every(x=>x===null||typeof x==='string'||typeof x==='number'));
});
test('missing scalar fields stay null, never zero-filled',()=>{
  const sandbox={};vm.runInNewContext('globalThis.collect=('+browserMemoryScalars.toString()+')',sandbox);
  assert.ok(Object.values(sandbox.collect()).every(x=>x===null));
});
test('one serial RPC chain returns four heap fields and original host brackets',async()=>{
  const f=fixture();assert.equal(f.observer.offer({original_ns:'77',samples:3},{request_ns:'1',response_ns:'2'}),true);
  assert.equal(f.observer.running,true);assert.equal(f.observer.offer({}),false);await flush();
  assert.equal(f.maxActive(),1);assert.equal(f.rows().length,1);const r=f.rows()[0];
  assert.equal(r.snapshot.values.original_ns,'77');assert.equal(r.snapshot.request_host_ns,'1');
  assert.equal(r.target.id,'owned-target');assert.equal(r.target.url,undefined);
  assert.equal(r.heap.usedSize.value,10);assert.equal(r.heap.backingStorageSize.value,4);
  assert.ok(r.requests.every(x=>x.request_ns!==null&&x.response_ns!==null&&x.status==='ok'));
  assert.equal(f.observer.status().unique_owned_isolates,1);
});
test('30s opportunities have no catch-up; version and process roles are cached',async()=>{
  const f=fixture();f.observer.offer({});await flush();
  f.setClock(29999999999n);assert.equal(f.observer.due(),false);
  f.setClock(30000000000n);assert.equal(f.observer.offer({}),true);await flush();
  f.setClock(3000000000000n);f.observer.offer({});await flush();
  assert.equal(f.rows().length,3);
  assert.equal(f.calls.filter(x=>x==='Browser.getVersion').length,1);
  assert.equal(f.calls.filter(x=>x==='SystemInfo.getProcessInfo').length,1);
  assert.equal(f.calls.filter(x=>x==='Runtime.getIsolateId').length,3);
  assert.equal(f.observer.status().unique_owned_isolates,1);
});
test('terminal roles are observed only at an eligible existing opportunity',async()=>{
  const f=fixture();f.observer.offer({});await flush();
  assert.equal(f.observer.offer({},{terminal:true}),false);
  assert.match(f.observer.status().end_process_roles,/unavailable/);
  f.setClock(30000000000n);f.observer.offer({},{terminal:true});await flush();
  assert.equal(f.calls.filter(x=>x==='SystemInfo.getProcessInfo').length,2);
  assert.equal(f.observer.status().end_process_roles,'observed');
});
test('absent/nonfinite heap fields remain explicitly unavailable',async()=>{
  const f=fixture({override:{'Runtime.getHeapUsage':()=>({usedSize:12,totalSize:NaN,backingStorageSize:-1})}});
  f.observer.offer({});await flush();const h=f.rows()[0].heap;
  assert.equal(h.usedSize.value,12);
  for(const key of ['totalSize','embedderHeapUsedSize','backingStorageSize'])
    assert.deepEqual(h[key],{status:'unavailable',value:null});
});
test('command rejection is incomplete evidence and permanently disables requests',async()=>{
  const f=fixture({override:{'Runtime.getHeapUsage':()=>{throw Error('unsupported');}}});
  f.observer.offer({});await flush();
  assert.equal(f.rows()[0].status,'incomplete');assert.match(f.rows()[0].error,/unsupported/);
  f.setClock(60000000000n);assert.equal(f.observer.offer({}),false);
});
test('timeout holds the uncancelled RPC slot until late settlement without another request',async()=>{
  const held=deferred(),f=fixture({override:{'Runtime.getHeapUsage':()=>held.promise}});
  f.observer.offer({});await flush();assert.equal(f.observer.pending.method,'Runtime.getHeapUsage');
  const before=f.calls.length;f.expire();assert.equal(f.observer.pending.method,'Runtime.getHeapUsage');
  assert.equal(f.rows().length,1);assert.match(f.rows()[0].requests.at(-1).status,/timeout_uncancelled/);
  f.setClock(90000000000n);assert.equal(f.observer.offer({}),false);assert.equal(f.calls.length,before);
  held.resolve({usedSize:9});await flush();assert.equal(f.observer.pending,null);
  assert.equal(f.calls.length,before);assert.equal(f.rows().length,1);assert.match(f.observer.disabled,/rpc_timeout/);
});
test('timeout/rejection from an attachment does not spawn a replacement session',async()=>{
  const held=deferred(),f=fixture();let attaches=0;
  f.observer.browserSession=()=>{attaches++;return held.promise;};
  f.observer.offer({});await flush();f.expire();f.setClock(60000000000n);
  assert.equal(f.observer.offer({}),false);assert.equal(attaches,1);
  held.reject(Error('owner closed'));await flush();assert.equal(f.observer.pending,null);
});
for(const [method,change,reason] of [
  ['Target.getTargetInfo',()=>({targetInfo:{targetId:'replacement',type:'page'}}),'target_changed'],
  ['Runtime.getIsolateId',()=>({id:'replacement-isolate'}),'isolate_changed']]) {
  test(reason+' disables before collecting replacement heap',async()=>{
    const f=fixture();f.observer.offer({});await flush();
    f.data[method]=change();f.setClock(30000000000n);const n=f.calls.filter(x=>x==='Runtime.getHeapUsage').length;
    f.observer.offer({});await flush();
    assert.equal(f.observer.disabled,reason);assert.equal(f.rows()[1].status,'incomplete');
    assert.equal(f.calls.filter(x=>x==='Runtime.getHeapUsage').length,n);
    assert.ok(f.observer.status().unique_owned_isolates<=1);
  });
}
test('missing/unsupported target and isolate identity are not invented',async()=>{
  for(const [method,value] of [['Target.getTargetInfo',{targetInfo:{type:'worker'}}],['Runtime.getIsolateId',{}]]) {
    const f=fixture({override:{[method]:()=>value}});f.observer.offer({});await flush();
    assert.equal(f.rows()[0].status,'incomplete');assert.ok(f.observer.disabled);
  }
});
test('process role cap and unavailable fields preserve unknown without guessed renderer PID',async()=>{
  const f=fixture({override:{'SystemInfo.getProcessInfo':()=>({})}});f.observer.offer({});await flush();
  assert.deepEqual(f.rows()[0].process_roles,{status:'missing',rows:null});
  assert.equal(f.rows()[0].renderer_pid,undefined);
  const excess=fixture({override:{'SystemInfo.getProcessInfo':()=>({processInfo:Array(65).fill({id:1,type:'renderer'})})}});
  excess.observer.offer({});await flush();assert.match(excess.rows()[0].error,/process_role_count_cap/);
});
test('snapshot allowlist discards object/pixel/handle fields without retaining them',async()=>{
  const f=fixture();const object={pixels:new Uint8Array(100000),handle:{circular:null}};object.handle.circular=object;
  f.observer.offer({original_ns:'7',samples:2,draws:object,pixels:object,error:'x'.repeat(1000)});await flush();
  const r=f.rows()[0];assert.equal(r.snapshot.values.draws,null);assert.equal(r.snapshot.values.pixels,undefined);
  assert.equal(r.snapshot.values.error.length,256);assert.ok(f.sink.lines[0].length<=8192);
});
test('journal row/byte/row-count limits are hard, including metadata',()=>{
  for(const options of [{maxRowBytes:20},{maxBytes:20}]) {
    const j=new BrowserMemoryJournal(new Sink(),options);assert.equal(j.write({metadata:'x'.repeat(50)}),false);
    assert.equal(j.rows,0);assert.equal(j.bytes,0);assert.equal(j.error,'scalar_journal_quota');
  }
  const j=new BrowserMemoryJournal(new Sink());
  for(let i=0;i<246;i++)assert.equal(j.write({i}),true);
  assert.equal(j.write({i:246}),false);assert.equal(j.rows,246);assert.ok(j.bytes<=4*1024**2);
});
test('writer busy, callback failure, stream error and sync throw disable observer without throwing',async()=>{
  for(const kind of ['busy','callback','event','throw']) {
    const f=fixture();
    if(kind==='busy'){f.sink.hold=true;f.journal.write({prior:true});}
    if(kind==='callback')f.sink.write=(_raw,callback)=>{callback(Error('callback_fail'));return true;};
    if(kind==='event')f.sink.emit('error',Error('stream_fail'));
    if(kind==='throw')f.sink.write=()=>{throw Error('write_fail');};
    f.observer.offer({});await flush();
    assert.ok(f.journal.status().error||f.observer.disabled);assert.equal(f.observer.offer({}),false);
    assert.equal(f.observer.pending,null);
  }
});
test('owned close fences requests even while an RPC remains unsettled',async()=>{
  const held=deferred(),f=fixture({override:{'Runtime.getHeapUsage':()=>held.promise}});
  f.observer.offer({});await flush();f.observer.stop();
  assert.equal(f.observer.pending.method,'Runtime.getHeapUsage');
  f.setClock(90000000000n);assert.equal(f.observer.offer({}),false);
  held.reject(Error('browser ownership close'));await flush();
  await f.journal.close();assert.equal(f.observer.pending,null);assert.equal(f.rows().length,0);
  assert.equal(f.journal.closed,true);
});
test('writer close has a bounded500ms deadline and destroys owned stalled stream',async()=>{
  const sink=new Sink(),j=new BrowserMemoryJournal(sink);sink.end=()=>{};
  let expire;const close=j.close({setTimer:(fn,ms)=>{assert.equal(ms,500);expire=fn;return 1;},clearTimer:()=>{}});
  expire();await close;assert.equal(sink.destroyed,true);assert.equal(j.error,'writer_close_timeout');
});
test('integration does not await diagnostics; owned browser/archive cleanup survives diagnostic and browser failure',async()=>{
  const source=fs.readFileSync(new URL('./g4_browser.mjs',import.meta.url),'utf8');
  const observe=source.slice(source.indexOf('  const observe ='),source.indexOf('  const sleep ='));
  assert.ok(observe.indexOf('qualificationMemoryScalars')<observe.indexOf('samples: p.samples.splice'));
  assert.ok(observe.indexOf('await writeOriginal(row)')<observe.indexOf('memoryObserver?.offer'));
  assert.ok(!/await\s+memoryObserver/.test(source));
  const cleanup=source.slice(source.indexOf("  memoryObserver?.stop();"),source.indexOf("\n}\nconsole.log"));
  const order=[],result={verdict:'Pass browser stimulus only'};
  const sandbox={networkObserver:{close(){order.push('network_close');},status:()=>({phase:'closed'})},memoryObserver:{stop(){order.push('stop');},status:()=>({disabled:'diagnostic_failure'})},
    memoryJournal:{close:async()=>{order.push('journal_close');}},memorySetupError:null,
    browser:{close:async()=>{order.push('browser_close');throw Error('close_failed');}},
    archive:{close:async()=>{order.push('archive_close');},total:10},rolling:true,gzip:null,file:null,
    compressedBytes:0,rawBytes:1,result,out:'/private',path:{join:(...x)=>x.join('/')},
    fs:{writeFileSync(){order.push('result_write');}}};
  await vm.runInNewContext('(async()=>{'+cleanup+'})()',sandbox);
  assert.deepEqual(order,['stop','browser_close','network_close','archive_close','journal_close','result_write']);
  assert.equal(result.verdict,'Fail');assert.match(result.browser_close_error,/close_failed/);
});
test('mock-only scalar and collector overhead records bounded operation counts, not browser timing',async()=>{
  const f=fixture();const began=performance.now();
  for(let i=0;i<246;i++){f.setClock(BigInt(i)*30000000000n);f.observer.offer({samples:7,original_ns:String(i)});await flush();}
  const elapsed=performance.now()-began;
  assert.equal(f.rows().length,246);assert.equal(f.maxActive(),1);
  const result={scope:'Node mock only; no Chromium/control/actual timing claim',observations:246,
    elapsed_ms:elapsed,mean_mock_ms:elapsed/246,requests:f.calls.length,
    maximum_rpc_in_flight:f.maxActive(),maximum_row_bytes:Math.max(...f.sink.lines.map(x=>x.length)),
    journal_bytes:f.journal.bytes};
  const sandbox={teleopCamera:{nsNow:()=> '123',http:{snapshot:()=>({})}},qualification:{samples:[],draws:[],captures:[]}};
  vm.runInNewContext('globalThis.collect=('+browserMemoryScalars.toString()+')',sandbox);
  const scalarStart=performance.now();
  for(let i=0;i<10000;i++)sandbox.collect();
  result.scalar_mock_calls=10000;result.scalar_mock_elapsed_ms=performance.now()-scalarStart;
  if(process.env.G4_MEMORY_MOCK_OVERHEAD_PATH)
    fs.writeFileSync(process.env.G4_MEMORY_MOCK_OVERHEAD_PATH,JSON.stringify(result,null,2)+'\n');
});

test('a response past500ms is late even if the event-loop timer has not fired',async()=>{
  const held=deferred(),f=fixture({override:{'Runtime.getHeapUsage':()=>held.promise}});
  f.observer.offer({});await flush();f.setClock(500000000n);held.resolve({usedSize:10});await flush();
  assert.match(f.observer.disabled,/rpc_timeout/);assert.equal(f.observer.pending,null);
  assert.equal(f.rows()[0].status,'incomplete');assert.equal(f.calls.includes('Memory.getDOMCounters'),false);
});
test('journal asynchronous failure/capacity prevents further RPCs at the next opportunity',async()=>{
  for(const fail of ['error','capacity','busy']) {
    const f=fixture();f.observer.offer({});await flush();const n=f.calls.length;
    if(fail==='error')f.sink.emit('error',Error('late_writer_error'));
    if(fail==='capacity')f.journal.maxRows=1;
    if(fail==='busy')f.journal.busy=true;
    f.setClock(30000000000n);assert.equal(f.observer.offer({}),false);assert.equal(f.calls.length,n);
    assert.match(f.observer.disabled,/writer:/);
  }
});
test('snapshot collection error remains incomplete while valid CDP scalars may still be saved',async()=>{
  const f=fixture();f.observer.offer({error:'getter failed'});await flush();
  assert.equal(f.rows()[0].status,'incomplete');assert.equal(f.rows()[0].error,'scalar_snapshot_failed');
  assert.equal(f.rows()[0].heap.usedSize.value,10);
});

test('actual snapshot function preserves all original drain contents and sequencing against preimage',async()=>{
  const current=fs.readFileSync(new URL('./g4_browser.mjs',import.meta.url),'utf8');
  const before="  const observe = async () => {\n    const row = JSON.parse(await page.evaluate(() => {\n      const app = teleopCamera, p = qualification, proof = app.view.proof;\n      return JSON.stringify({kind: 'browser_snapshot', original_ns: app.nsNow(), phase: p.phase,\n        course_time_s: p.start === null ? null : Math.max(0, Number(BigInt(app.nsNow()) - p.start) / 1e9),\n        state: app.control.snapshot(), frames: app.frames, shown: app.shown,\n        capture: app.view.frame?.capture(), interaction: app.view.interactionReceipt,\n        samples: p.samples.splice(0, 512), markers: p.markers.splice(0, 32),\n        grant_bindings: p.bindings.splice(0, p.bindings.length), attachment: app.session.bootstrap.attachment ?? [0, 0, 0],\n        translation_gain: app.session.bootstrap.translation_gain ?? 2,\n        draws: p.draws.splice(0, 512), captures: p.captures.splice(0, 512),\n        frameHistory: app.drainFrameHistory(512), frameRequests: app.drainFrameRequestHistory(512),\n        http: app.http.drainHistory(2048), http_transport: app.http.snapshot(),\n        clocks: app.drainClockHistory(256), sessions: app.sessions,\n        session_events: app.drainSessionEvents(64), errors: app.errors, probe_errors: p.errors,\n        clock_proof: proof ? {epoch: proof.epoch, lower: proof.lower, upper: proof.upper,\n          established: proof.established, expires: proof.expires, drift: proof.drift} : null},\n        (_key, value) => typeof value === 'bigint' ? String(value) : value);\n    }));\n    if (row.clocks.start !== expectedClockStart || row.clocks.end !== row.clocks.start + row.clocks.rows.length ||\n        row.clocks.dropped !== 0) throw Error('clock_original_drain_sequence_or_loss');\n    if (row.session_events.start !== expectedSessionStart ||\n        row.session_events.end !== row.session_events.start + row.session_events.rows.length ||\n        row.session_events.dropped !== 0) throw Error('session_event_original_drain_sequence_or_loss');\n    if (row.http.start !== expectedHttpStart || row.http.end !== row.http.start + row.http.rows.length ||\n        row.http.remaining !== 0 || row.http.counts.historyDropped !== 0) throw Error('http_original_drain_sequence_or_loss');\n    expectedClockStart = row.clocks.end;\n    expectedSessionStart = row.session_events.end;\n    expectedHttpStart = row.http.end;\n    if(rolling)row.selected_event_action_ids=pendingEventIds.splice(0);\n    await writeOriginal(row);\n    retainMotionMarkers(originalMotionMarkers, row.markers);\n    absorbHttp(row.http);\n    if (row.errors.length || row.probe_errors.length) throw Error('browser errors: ' + JSON.stringify([row.errors, row.probe_errors]));\n    return row;\n  };\n\n";
  const run=async source=>{
    const snap={};const receipts=[];
    const drain=(rows=[])=>({start:0,end:rows.length,dropped:0,rows});
    const app={nsNow:()=> '100',frames:7,shown:{epoch:'e'},session:{bootstrap:{}},
      control:{snapshot:()=>({enabled:true})},view:{proof:null,frame:{capture:()=>({frame:1})},interactionReceipt:{}},
      drainFrameHistory:()=>drain([1]),drainFrameRequestHistory:()=>drain([2]),
      http:{drainHistory:()=>({...drain([]),remaining:0,counts:{historyDropped:0}}),snapshot:()=>({pendingActions:0})},
      drainClockHistory:()=>drain([]),sessions:{},drainSessionEvents:()=>drain([]),errors:[]};
    const qualification={phase:'course',start:0n,samples:[{source:1}],markers:[{name:'m'}],bindings:[],
      draws:[{draw:1}],captures:[{capture:1}],errors:[]};
    const browser=vm.createContext({teleopCamera:app,qualification,
      qualificationMemoryScalars:()=>({original_ns:'99',samples:1})});
    const state={teleopCamera:app};
    const sandbox={networkObserver:{assertActive(){}},process:{hrtime:{bigint:()=>20n}},expectedClockStart:0,expectedSessionStart:0,expectedHttpStart:0,
      rolling:false,pendingEventIds:[],writeOriginal:async row=>receipts.push(JSON.parse(JSON.stringify(row))),
      retainMotionMarkers:()=>{},originalMotionMarkers:new Map(),absorbHttp:()=>{},
      memoryObserver:{due:()=>true,offer:(scalar,meta)=>{snap.scalar=scalar;snap.meta=meta;}},
      page:{evaluate:async(fn,arg)=>{browser.arg=arg;return vm.runInContext('('+fn.toString()+')(arg)',browser);}}};
    const start=source.indexOf('  const observe ='),end=source.indexOf('  const sleep =',start);
    const outer=vm.createContext(sandbox);vm.runInContext(source.slice(start,end)+'globalThis.runObserve=observe;',outer);
    const row=await outer.runObserve();
    assert.equal(qualification.samples.length,0);assert.equal(qualification.draws.length,0);
    assert.equal(qualification.captures.length,0);return {row:JSON.parse(JSON.stringify(row)),receipts,snap};
  };
  const a=await run(before),b=await run(current);
  assert.deepEqual(b.row,a.row);assert.deepEqual(b.receipts,a.receipts);
  assert.equal(b.snap.meta.original_snapshot_ns,'100');assert.equal(b.snap.scalar.original_ns,'99');
});

test('owned process start_ticks brackets bind exact reported PIDs; missing/invalid stays unjoined',()=>{
  const stat=(pid,ticks)=>pid+' (name with ) spaces) '+Array.from({length:20},(_,i)=>i===19?ticks:'0').join(' ');
  let clock=1n,reads=0;
  const row=browserProcessIdentity(123,pid=>{reads++;return stat(pid,'777');},()=>clock++);
  assert.deepEqual(row,{status:'observed',start_ticks:'777',request_ns:'1',response_ns:'2'});
  const missing=browserProcessIdentity(123,()=>{throw Error('process gone');},()=>clock++);
  assert.equal(missing.status,'unjoined');assert.equal(missing.start_ticks,null);
  const reused=browserProcessIdentity(123,()=>stat(123,'999'),()=>clock++);
  assert.equal(reused.start_ticks,'999');
  const wrong=browserProcessIdentity(123,()=>stat(456,'777'));assert.equal(wrong.status,'unjoined');
  const invalid=browserProcessIdentity('../bad',()=>{reads++;throw Error('must not read');});
  assert.equal(invalid.status,'unjoined');assert.equal(reads,1);
});
test('process-role lifetime callback applies only to reported capped IDs',async()=>{
  const f=fixture();const ids=[];f.observer.processIdentity=pid=>{ids.push(pid);return {status:'observed',start_ticks:'7'};};
  f.observer.offer({});await flush();assert.deepEqual(ids,[123]);
  assert.deepEqual(f.rows()[0].process_roles.rows[0].lifetime,{status:'observed',start_ticks:'7'});
});
test('teardown interruption stays missing after pending RPC settles without a late row',async()=>{
  const held=deferred(),f=fixture({override:{'Runtime.getHeapUsage':()=>held.promise}});
  f.observer.offer({});await flush();f.observer.stop();
  assert.equal(f.observer.status().incomplete,1);
  held.reject(Error('owned close settled'));await flush();
  assert.equal(f.observer.status().rpc_pending,null);assert.equal(f.observer.status().incomplete,1);
  assert.equal(f.observer.status().interrupted.pending_method,'Runtime.getHeapUsage');
  assert.equal(f.rows().length,0);
});
test('diagnostic close rejection cannot mask owned browser/archive failure or skip result output',async()=>{
  const source=fs.readFileSync(new URL('./g4_browser.mjs',import.meta.url),'utf8');
  const cleanup=source.slice(source.indexOf('  memoryObserver?.stop();'),source.indexOf('\n}\nconsole.log'));
  const order=[],result={verdict:'Fail',error:'original_failure'};
  const sandbox={networkObserver:{close(){order.push('network_close');},status:()=>({phase:'closed'})},memoryObserver:{stop(){},status:()=>({incomplete:1})},
    memoryJournal:{close:async()=>{order.push('diagnostic');throw Error('diagnostic_close');}},memorySetupError:null,
    browser:{close:async()=>{order.push('browser');throw Error('browser_close');}},
    archive:{close:async reason=>{order.push('archive');assert.equal(reason,'original_failure');throw Error('archive_close');},total:10},
    rolling:true,gzip:null,file:null,compressedBytes:0,rawBytes:1,result,out:'/private',
    path:{join:(...x)=>x.join('/')},fs:{writeFileSync(){order.push('result');}}};
  await vm.runInNewContext('(async()=>{'+cleanup+'})()',sandbox);
  assert.deepEqual(order,['browser','network_close','archive','diagnostic','result']);
  assert.equal(result.error,'original_failure');assert.match(result.gzip_error,/archive_close/);
  assert.match(result.memory_observation.setup_error,/diagnostic_close/);
});
