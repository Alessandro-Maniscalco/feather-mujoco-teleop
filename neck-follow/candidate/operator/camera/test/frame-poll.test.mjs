// Execute the actual application loop with controlled I/O; no copied poll algorithm.
import test from 'node:test';
import assert from 'node:assert/strict';
import {readFile} from 'node:fs/promises';
import vm from 'node:vm';

const source=await readFile(new URL('../app.mjs',import.meta.url),'utf8');
const pixels=source.slice(source.indexOf('async function pixels() {'),source.indexOf('\nvoid clock();void pixels();void sessions();'));
assert.ok(pixels.startsWith('async function pixels() {')&&pixels.endsWith('}'));
const install=source.slice(source.indexOf('function installControl('),source.indexOf('\ninstallControl();'));
const A='a'.repeat(64),B='b'.repeat(64);
const selected='distinct_packet_no_idle_v1';

async function run(policy,steps,{initial={},onSleep=()=>{},onRecover=()=>{},offerError=false,decoderClosed=false}={}){
  const events=[],sleeps=[],offers=[],requests=[];let cursor=0,inflight=0,maxInflight=0,disconnects=0,disarms=0,recoveries=0;
  let diagnosticClock=0;const frameRequests=[];
  const state={nsNow:()=>String(++diagnosticClock),recordFrameRequest:row=>frameRequests.push(row),closed:false,controlGeneration:0,sessionTransition:false,etag:null,
    session:{bootstrap:policy===undefined?{}:{frame_poll_policy:policy}},...initial};
  state.view={disconnect(){disconnects++;}};
  state.disarm=()=>{disarms++;};
  state.decoder={closed:decoderClosed,offer(bytes){offers.push(Array.from(bytes));events.push('offer');if(offerError)throw Error('Controlled decoder refusal');}};
  state.recoverMedia=async reason=>{recoveries++;events.push(reason);onRecover(state);};
  state.setTimeout=(resolve,ms)=>{sleeps.push(ms);events.push('sleep');onSleep(state,sleeps.length);queueMicrotask(resolve);};
  state.Uint8Array=Uint8Array;state.AbortSignal=AbortSignal;
  state.fetch=async(url,options)=>{
    assert.equal(url,'/frame');assert.equal(options.cache,'no-store');assert.ok(options.signal instanceof AbortSignal);
    assert.ok(cursor<steps.length,'loop made an unplanned request');
    const row=steps[cursor++];requests.push(JSON.parse(JSON.stringify(options.headers)));events.push('fetch');
    maxInflight=Math.max(maxInflight,++inflight);
    if(row.finish)state.closed=true;
    if(row.error){inflight--;throw Error('Controlled fetch failure');}
    return {status:row.status,headers:{get:name=>{assert.equal(name,'ETag');return row.tag??null;}},
      async arrayBuffer(){
        events.push('body');inflight--;row.afterBody?.(state);
        if(row.bodyError)throw Error('Controlled body failure');
        return new Uint8Array(row.bytes??[cursor]).buffer;
      }};
  };
  // Non-200 responses have no body and complete upon fetch. No parallel request
  // can be hidden by a bodyless response in the tests below.
  const fetcher=state.fetch;state.fetch=async(...args)=>{
    const result=await fetcher(...args);if(result.status!==200)inflight--;return result;
  };
  const context=vm.createContext(state);new vm.Script(pixels).runInContext(context);
  await context.pixels();assert.equal(cursor,steps.length);assert.equal(inflight,0);assert.equal(maxInflight,steps.length?1:0);
  return {events,sleeps,offers,requests,frameRequests,disconnects,disarms,recoveries,state};
}

test('selected policy immediately requests after distinct successful packet, preserving conditional request identity',async()=>{
  const r=await run(selected,[{status:200,tag:A,bytes:[11,12]},{status:200,tag:B,bytes:[21,22]},{status:304,finish:true}]);
  assert.deepEqual(r.events,['fetch','body','offer','fetch','body','offer','fetch','sleep']);
  assert.deepEqual(r.sleeps,[16]);assert.deepEqual(r.offers,[[11,12],[21,22]]);
  assert.deepEqual(r.requests,[{}, {'If-None-Match':A},{'If-None-Match':B}]);
  assert.equal(r.state.etag,B);assert.equal(r.disarms,0);
});

test('unselected profiles retain 16 ms after every successful response',async()=>{
  const r=await run(undefined,[{status:200,tag:A},{status:200,tag:B},{status:304,finish:true}]);
  assert.deepEqual(r.sleeps,[16,16,16]);assert.equal(r.offers.length,2);
});

for(const status of [204,304])test(`selected ${status} idle replies remain bounded by16 ms`,async()=>{
  const r=await run(selected,[{status},{status,finish:true}]);
  assert.deepEqual(r.sleeps,[16,16]);assert.deepEqual(r.offers,[]);
});

for(const tag of [null,'',A,'invalid',`"${B}"`,`W/"${B}"`])test(`200 response without a distinct canonical content identity retains wait: ${JSON.stringify(tag)}`,async()=>{
  const r=await run(selected,[{status:200,tag:A},{status:200,tag},{status:304,finish:true}]);
  assert.deepEqual(r.sleeps,[16,16]);assert.equal(r.offers.length,2);
});

for(const changed of ['generation','transition'])test(`old response cannot cross ${changed} fence or remove idle wait`,async()=>{
  const r=await run(selected,[{status:200,tag:A,afterBody:s=>{if(changed==='generation')s.controlGeneration++;else s.sessionTransition=true;}},{status:204,finish:true}],
    {onSleep:s=>{s.sessionTransition=false;}});
  assert.deepEqual(r.sleeps,[16,16]);assert.deepEqual(r.offers,[]);assert.equal(r.state.etag,null);
  assert.equal(r.disarms,0);
});

for(const failure of ['fetch','body','status','offer'])test(`selected ${failure} failure retains disarm and bounded retry`,async()=>{
  const first=failure==='fetch'?{error:true}:failure==='status'?{status:503}:{status:200,tag:A,bodyError:failure==='body'};
  const r=await run(selected,[first,{status:204,finish:true}],{offerError:failure==='offer'});
  assert.deepEqual(r.sleeps,[16,16]);assert.equal(r.disconnects,1);assert.equal(r.disarms,1);
});

test('session transition waits without fetching, then polls normally',async()=>{
  const r=await run(selected,[{status:204,finish:true}],{initial:{sessionTransition:true},onSleep:s=>{s.sessionTransition=false;}});
  assert.deepEqual(r.events,['sleep','fetch','sleep']);assert.deepEqual(r.sleeps,[16,16]);
});

test('closed decoder recovers and waits before retry; polling does not bypass recovery',async()=>{
  const r=await run(selected,[{status:204,finish:true}],
    {decoderClosed:true,onRecover:s=>{s.decoder.closed=false;}});
  assert.equal(r.recoveries,1);assert.deepEqual(r.events,['decoder_closed','sleep','fetch','sleep']);
  assert.deepEqual(r.sleeps,[16,16]);
});

test('retired failed response cannot disarm the newer generation',async()=>{
  const r=await run(selected,[{status:200,tag:A,bodyError:true,afterBody:s=>{s.controlGeneration++;}},{status:204,finish:true}]);
  assert.equal(r.disarms,0);assert.equal(r.disconnects,0);assert.deepEqual(r.sleeps,[16,16]);
});

test('loop shutdown starts no fetch',async()=>{
  const context=vm.createContext({closed:true});new vm.Script(pixels).runInContext(context);await context.pixels();
});

for(const policy of [null,true,1,'unknown'])test(`invalid explicit frame-poll bootstrap rejects before owner creation: ${JSON.stringify(policy)}`,()=>{
  let creates=0;const context=vm.createContext({session:{bootstrap:{frame_poll_policy:policy}},controlGeneration:0,view:{setPlacementPolicy(value){assert.equal(value,'capture-calibrated-v1');}},
    createControlOwner:()=>{creates++;return null;}});
  new vm.Script(install).runInContext(context);
  assert.throws(()=>context.installControl(),/Explicit frame poll policy/);assert.equal(creates,0);
});


test('unchanged200 source cannot spin requests without a16ms timer',async()=>{
  const r=await run(selected,[{status:200,tag:A},{status:200,tag:A},{status:200,tag:A},{status:200,tag:A,finish:true}]);
  assert.deepEqual(r.sleeps,[16,16,16]);assert.equal(r.offers.length,4);
});

test('failed decoder recovery does not fetch or remove its bounded wait',async()=>{
  const r=await run(selected,[],{decoderClosed:true,onRecover:s=>{s.closed=true;}});
  assert.equal(r.recoveries,1);assert.deepEqual(r.sleeps,[16]);assert.deepEqual(r.requests,[]);
});

const longPoll='distinct_frame_long_poll40_v1';
test('selected long poll declares exactly40ms and still waits16ms after idle',async()=>{
 const r=await run(longPoll,[{status:200,tag:A},{status:200,tag:B},{status:304,finish:true}]);
 assert.deepEqual(r.sleeps,[16]);assert.equal(r.offers.length,2);
 assert.deepEqual(r.requests,[{'X-Teleop-Frame-Wait-Ms':'40'},{'If-None-Match':A,'X-Teleop-Frame-Wait-Ms':'40'},{'If-None-Match':B,'X-Teleop-Frame-Wait-Ms':'40'}]);
 assert.deepEqual(r.frameRequests.map(x=>x.wait_ms),[40,40,40]);
 assert.deepEqual(r.frameRequests.map(x=>x.request_id),[1,2,3]);
 assert.ok(r.frameRequests.every(x=>BigInt(x.started_ns)<BigInt(x.response_ns)&&BigInt(x.response_ns)<BigInt(x.finished_ns)));
 assert.ok(r.frameRequests.slice(0,2).every(x=>x.bytes>0&&x.offered_ns&&x.generation_current));
});
for(const tag of [null,A,'bad','W/"'+B+'"'])test('long poll duplicate/missing/weak identity keeps16ms wait: '+JSON.stringify(tag),async()=>{
 const r=await run(longPoll,[{status:200,tag:A},{status:200,tag},{status:204,finish:true}]);assert.deepEqual(r.sleeps,[16,16]);
});
for(const changed of ['generation','transition'])test('long poll cannot adopt retired '+changed+' and records it',async()=>{
 const r=await run(longPoll,[{status:200,tag:A,afterBody:s=>{if(changed==='generation')s.controlGeneration++;else s.sessionTransition=true;}},{status:204,finish:true}],{onSleep:s=>s.sessionTransition=false});
 assert.equal(r.offers.length,0);assert.equal(r.state.etag,null);assert.equal(r.frameRequests[0].generation_current,false);assert.equal(r.frameRequests[0].offered_ns,undefined);
});
for(const failure of ['fetch','body','status','offer'])test('long poll '+failure+' failure retains original disarm/retry',async()=>{
 const first=failure==='fetch'?{error:true}:failure==='status'?{status:503}:{status:200,tag:A,bodyError:failure==='body'};
 const r=await run(longPoll,[first,{status:204,finish:true}],{offerError:failure==='offer'});assert.deepEqual(r.sleeps,[16,16]);assert.equal(r.disconnects,1);assert.equal(r.disarms,1);assert.equal(r.frameRequests[0].failed,true);
});

async function cadenceReplay(policy){
 // Controlled source25Hz and16ms response/main-thread overhead. This measures
 // actual pixels() behavior in a deterministic component model, not host FPS.
 let clock=0,inflight=0,maxInflight=0,requests=0;const offers=[],waits=[],diagnostics=[];
 const state={closed:false,controlGeneration:0,sessionTransition:false,etag:null,session:{bootstrap:{frame_poll_policy:policy}},
  nsNow:()=>String(clock*1e6),Uint8Array,AbortSignal,
  view:{disconnect(){throw Error('unexpected disconnect');}},disarm(){throw Error('unexpected disarm');},
  decoder:{closed:false,offer(bytes){offers.push({frame:bytes[0],received_ms:clock});}},
  recordFrameRequest:row=>diagnostics.push(row),
  setTimeout(resolve,ms){waits.push(ms);clock+=ms;queueMicrotask(resolve);},
  fetch:async(url,options)=>{
   maxInflight=Math.max(maxInflight,++inflight);requests++;
   let frame=Math.floor(clock/40),tag=frame.toString(16).padStart(64,'0');
   if(options.headers['X-Teleop-Frame-Wait-Ms']==='40'&&options.headers['If-None-Match']===tag){clock=(frame+1)*40;frame++;tag=frame.toString(16).padStart(64,'0');}
   const status=options.headers['If-None-Match']===tag?304:200;clock+=16;if(clock>=2000)state.closed=true;
   if(status!==200)inflight--;
   return {status,headers:{get:()=>tag},arrayBuffer:async()=>{inflight--;return new Uint8Array([frame]).buffer;}};
  }};
 const context=vm.createContext(state);new vm.Script(pixels).runInContext(context);await context.pixels();
 return {offers,rate:offers.filter(x=>x.received_ms<2000).length/2,requests,waits,maxInflight,diagnostics};
}
test('actual loop replay removes redundant304 requests without losing25Hz source frames',async()=>{
 const before=await cadenceReplay(selected),after=await cadenceReplay(longPoll);
 assert.ok(after.rate>=before.rate);assert.ok(after.rate>=22.5);assert.equal(before.maxInflight,1);assert.equal(after.maxInflight,1);
 assert.ok(after.requests<before.requests);assert.ok(before.waits.every(x=>x===16));
 assert.equal(after.waits.length,0);assert.equal(new Set(after.offers.map(x=>x.frame)).size,after.offers.length);
 console.log(JSON.stringify({scope:'deterministic actual-loop component model, not actual FPS',before:{rate:before.rate,requests:before.requests},after:{rate:after.rate,requests:after.requests}}));
});

test('actual request evidence writer/drain is bounded and preserves original records',()=>{
 const declaration=source.slice(source.indexOf('const frameRequestHistory=[];'),source.indexOf('async function pixels()'));
 const method=source.slice(source.indexOf('drainFrameRequestHistory(limit=256)'),source.indexOf(',\n  get errors(){return errors.slice();}'));
 assert.ok(method.startsWith('drainFrameRequestHistory'));const context=vm.createContext({});
 new vm.Script(declaration+';globalThis.diagnostic={'+method+'};').runInContext(context);
 const records=Array.from({length:4098},(_,i)=>({request_id:i+1,started_ns:String(i)}));
 for(const row of records)context.recordFrameRequest(row);
 const a=context.diagnostic.drainFrameRequestHistory(256),b=context.diagnostic.drainFrameRequestHistory(4096);
 assert.equal(a.start,0);assert.equal(a.end,256);assert.equal(b.start,256);assert.equal(b.end,4096);assert.equal(b.dropped,2);
 assert.deepEqual(Array.from(a.rows),records.slice(0,256));assert.deepEqual(Array.from(b.rows),records.slice(256,4096));
 for(const invalid of[0,-1,4097,1.5,'1',null])assert.throws(()=>context.diagnostic.drainFrameRequestHistory(invalid),/Bounded request/);
 assert.equal(context.diagnostic.drainFrameRequestHistory().rows.length,0);
});
