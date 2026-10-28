// Controlled I/O executes production pixels(), retaining the exact old loop oracle.
import test from 'node:test';
import assert from 'node:assert/strict';
import vm from 'node:vm';
import {readFile} from 'node:fs/promises';
import {createHash} from 'node:crypto';

const source=await readFile(new URL('../app.mjs',import.meta.url),'utf8');
const loop=source.slice(source.indexOf('async function pixels() {'),source.indexOf('\nvoid clock();void pixels();void sessions();'));
const before=await readFile(new URL('./fixtures/frame-poll-before-cycle-v1.txt',import.meta.url),'utf8');
assert.equal(createHash('sha256').update(before).digest('hex'),'9aa6f80e18ec1cff7928a8c3f8b309a35015d9740a1ab26b9d0e82ccbda1b2cb');
const originalBytes=await readFile(new URL('./fixtures/frame-poll-original525.json',import.meta.url));
assert.equal(createHash('sha256').update(originalBytes).digest('hex'),'f7aa2091fddb90d5213c37b126c8df901757781e31d1d5e4d68db3d2577c7383');
const original=JSON.parse(originalBytes);
const policy='distinct_frame_long_poll40_idle_cycle16_v1',old='distinct_frame_long_poll40_v1';
const A='a'.repeat(64),B='b'.repeat(64);

async function run(script,selected,rows,{initial={},onSleep=()=>{},onRecover=()=>{}}={}){
  let cursor=0,active=0,maxActive=0;const sleeps=[],events=[],requests=[],offers=[],records=[];
  const times=rows.flatMap((r,i)=>{
    if(r.times)return r.times;
    const start=1000000000n+BigInt(i)*100000000n,finish=start+BigInt(r.elapsed??40000000);
    return (r.error?[start,finish]:r.status!==200||r.bodyError?[start,finish,finish]:
      (r.offerError||r.retiredBody)?[start,finish,finish,finish]:[start,finish,finish,finish,finish]).map(String);
  });
  const state={closed:false,controlGeneration:0,sessionTransition:false,etag:A,
    session:{bootstrap:selected===undefined?{}:{frame_poll_policy:selected}},...initial,
    Uint8Array,AbortSignal,nsNow(){assert.ok(times.length,'unplanned clock read');return times.shift();},
    recordFrameRequest:r=>records.push(r),
    view:{disconnect(){events.push('disconnect');}},disarm(){events.push('disarm');},
    setTimeout(resolve,ms){sleeps.push(ms);events.push('sleep:'+ms);onSleep(state);queueMicrotask(resolve);},
    recoverMedia:async reason=>{events.push(reason);onRecover(state);}};
  state.decoder={closed:!!initial.decoderClosed,offer(bytes){
    offers.push(Array.from(bytes));events.push('offer');
    if(rows[cursor-1].offerError)throw Error('controlled offer failure');
  }};
  state.fetch=async(url,options)=>{
    assert.equal(url,'/frame');assert.equal(options.cache,'no-store');assert.ok(options.signal instanceof AbortSignal);
    assert.ok(cursor<rows.length,'unplanned fetch');
    const r=rows[cursor++];maxActive=Math.max(maxActive,++active);
    requests.push({...options.headers});events.push('fetch');if(cursor===rows.length)state.closed=true;
    r.afterFetch?.(state);
    if(r.error){active--;throw Error('controlled fetch failure');}
    if(r.status!==200)active--;
    return {status:r.status,headers:{get:name=>{assert.equal(name,'ETag');return r.tag??null;}},
      async arrayBuffer(){active--;events.push('body');r.afterBody?.(state);
        if(r.bodyError)throw Error('controlled body failure');return new Uint8Array(r.bytes??[cursor]).buffer;}};
  };
  const context=vm.createContext(state);new vm.Script(script).runInContext(context);await context.pixels();
  assert.equal(cursor,rows.length);assert.equal(active,0);assert.equal(maxActive,rows.length?1:0);assert.equal(times.length,0);
  return {sleeps,events,requests,offers,records:JSON.parse(JSON.stringify(records))};
}

for(const [elapsed,wait] of [[0,16],[1,16],[1000000,15],[15000000,1],[15999999,1],[16000000,0],[40000000,0],[69600001,0]]){
  test('valid matching304 credits original local elapsed '+elapsed+' ns',async()=>{
    const r=await run(loop,policy,[{status:304,tag:A,elapsed}]);
    assert.deepEqual(r.sleeps,wait?[wait]:[]);assert.equal(r.offers.length,0);
    assert.deepEqual(r.requests,[{'If-None-Match':A,'X-Teleop-Frame-Wait-Ms':'40'}]);
    assert.equal(r.records[0].wait_ms,40);assert.equal(r.records[0].generation_current,true);
  });
}
for(const bad of [null,undefined,NaN,Infinity,-1,1,{},[],true,'','-1','NaN','Infinity','1e9','1.0',' 1','01','1\n','10000000000000000000']){
  for(const field of [0,1,2])test('invalid original timestamp retains full backoff '+field+' '+String(bad),async()=>{
    const times=['1000000000','1040000000','1040000000'];times[field]=bad;
    const r=await run(loop,policy,[{status:304,tag:A,times}]);assert.deepEqual(r.sleeps,[16]);
  });
}
for(const times of [['1040000000','1000000000','1040000000'],['1000000000','1040000000','1030000000'],['1040000000','1040000000','1000000000']]){
  test('regressing original clock cannot credit time '+times.join('/'),async()=>{
    const r=await run(loop,policy,[{status:304,tag:A,times}]);assert.deepEqual(r.sleeps,[16]);
  });
}
for(const request of [null,'',A.toUpperCase(),'invalid','"'+A+'"','W/"'+A+'"']){
  test('noncanonical request identity cannot authorize idle credit '+request,async()=>{
    const r=await run(loop,policy,[{status:304,tag:request}],{initial:{etag:request}});assert.deepEqual(r.sleeps,[16]);
  });
}
for(const response of [null,'',B,A.toUpperCase(),'invalid','"'+A+'"','W/"'+A+'"']){
  test('missing/mismatched response identity cannot authorize idle credit '+response,async()=>{
    const r=await run(loop,policy,[{status:304,tag:response}]);assert.deepEqual(r.sleeps,[16]);
  });
}
for(const fence of ['generation','transition'])test('valid304 from retired '+fence+' keeps full wait',async()=>{
  const r=await run(loop,policy,[{status:304,tag:A,afterFetch:s=>{if(fence==='generation')s.controlGeneration++;else s.sessionTransition=true;}}]);
  assert.deepEqual(r.sleeps,[16]);assert.equal(r.records[0].generation_current,false);assert.equal(r.offers.length,0);
});
test('304 credit is not inherited from a policy installed during the request',async()=>{
  const r=await run(loop,old,[{status:304,tag:A,afterFetch:s=>s.session.bootstrap.frame_poll_policy=policy}]);
  assert.deepEqual(r.sleeps,[16]);
});
for(const [label,row] of Object.entries({
  empty:{status:204},duplicate:{status:200,tag:A},malformed:{status:200,tag:'bad'},
  fetch:{error:true},body:{status:200,tag:B,bodyError:true},status:{status:503},offer:{status:200,tag:B,offerError:true}
})){
  test('cycle policy keeps existing '+label+' backoff and failure semantics',async()=>{
    const now=await run(loop,policy,[row]),baseline=await run(before,old,[row]);
    assert.deepEqual(now,baseline);assert.deepEqual(now.sleeps,[16]);
  });
}
test('distinct successful packet remains immediate and unchanged original clocks are recorded',async()=>{
  const rows=[{status:200,tag:B},{status:304,tag:B}];
  const r=await run(loop,policy,rows);assert.deepEqual(r.sleeps,[]);assert.deepEqual(r.offers,[[1]]);
  assert.equal(r.records[1].request_etag,B);assert.equal(r.records[0].offered_ns,'1040000000');
});
for(const mode of ['transition','recovery'])test(mode+' cannot bypass its full16ms wait',async()=>{
  const config=mode==='transition'?{initial:{sessionTransition:true},onSleep:s=>s.sessionTransition=false}:
    {initial:{decoderClosed:true},onRecover:s=>s.decoder.closed=false};
  const r=await run(loop,policy,[{status:304,tag:A}],config);assert.deepEqual(r.sleeps,[16]);
});
test('retired failed body does not disconnect newer generation',async()=>{
  const r=await run(loop,policy,[{status:200,tag:B,bodyError:true,afterBody:s=>s.controlGeneration++}]);
  assert.deepEqual(r.events,['fetch','body','sleep:16']);assert.equal(r.records[0].failed,true);
});
test('shutdown starts no request',async()=>{
  const context=vm.createContext({closed:true});new vm.Script(loop).runInContext(context);await context.pixels();
});
const cases=[
  [{status:200,tag:B},{status:304,tag:B}], [{status:304,tag:A}], [{status:204}],
  [{status:200,tag:A}], [{status:200,tag:'bad'}], [{error:true}],
  [{status:200,tag:B,bodyError:true}], [{status:503}], [{status:200,tag:B,offerError:true}],
  [{status:304,tag:A,afterFetch:s=>s.controlGeneration++}],
  [{status:200,tag:B,retiredBody:true,afterBody:s=>s.sessionTransition=true}]
];
for(const selected of [undefined,'distinct_packet_no_idle_v1',old]){
  test('all old policy observations match exact preserved source '+selected,async()=>{
    for(const rows of cases)assert.deepEqual(await run(loop,selected,rows),await run(before,selected,rows));
  });
}
test('exact original525 request338 reproduces old timer and exercises prospective branch only',async()=>{
  const rows=original.requests.map(r=>({status:r.status,tag:r.response_etag,
    times:[r.started_ns,r.response_ns,...(r.status===200?[r.body_ns,r.offered_ns]:[]),r.finished_ns]}));
  const initial={etag:original.requests[0].request_etag};
  const baseline=await run(before,old,rows,{initial}),retained=await run(loop,old,rows,{initial}),candidate=await run(loop,policy,rows,{initial});
  assert.deepEqual(retained,baseline);assert.deepEqual(baseline.sleeps,[16]);assert.deepEqual(candidate.sleeps,[]);
  assert.deepEqual(candidate.records,baseline.records);assert.deepEqual(candidate.offers,baseline.offers);
  assert.deepEqual(candidate.requests,baseline.requests);
  console.log(JSON.stringify({scope:'controlled exact original request timestamps/status/ETags; synthetic packet bytes, not historical counterfactual',original_request_id:338,old_timer_ms:16,prospective_timer_ms:0,original_next_start_gap_ns:39599999}));
});
async function quiet(script,selected,elapsed){
  const rows=Array.from({length:100},()=>({status:304,tag:A,elapsed}));
  const r=await run(script,selected,rows);return {requests:rows.length,elapsed_ns:rows.length*elapsed,added_timer_ms:r.sleeps.reduce((a,b)=>a+b,0)};
}
for(const elapsed of [0,1000000,8000000,15999999,16000000,40000000]){
  test('repeated unchanged replies retain bounded request-cycle floor '+elapsed,async()=>{
    const baseline=await quiet(before,old,elapsed),candidate=await quiet(loop,policy,elapsed);
    assert.ok(candidate.elapsed_ns+candidate.added_timer_ms*1e6>=100*16000000);
    assert.equal(baseline.added_timer_ms,1600);
    if(elapsed===40000000){
      assert.equal(candidate.added_timer_ms,0);
      console.log(JSON.stringify({scope:'controlled quiet unchanged source; excludes scheduler/network overhead',old_nominal_requests_per_s:1e9/(elapsed+16000000),prospective_nominal_requests_per_s:1e9/elapsed}));
    }
  });
}
const install=source.slice(source.indexOf('function installControl('),source.indexOf('\ninstallControl();'));
test('selected new bootstrap reaches owner construction; unknown successor is rejected before it',()=>{
  for(const value of [policy,policy+'x']){
    let creates=0;const state={session:{bootstrap:{frame_poll_policy:value}},controlGeneration:0,view:{setPlacementPolicy(value){assert.equal(value,'capture-calibrated-v1');}},createControlOwner(){creates++;throw Error('owner boundary');}};
    const context=vm.createContext(state);new vm.Script(install).runInContext(context);
    assert.throws(()=>context.installControl(),value===policy?/owner boundary/:/Explicit frame poll policy/);
    assert.equal(creates,value===policy?1:0);
  }
});

for(const [label,row] of Object.entries({disconnect:{error:true},unavailable:{status:503}})){
  test('current cycle '+label+' explicitly disconnects and disarms without offering a packet',async()=>{
    const r=await run(loop,policy,[row]);
    assert.deepEqual(r.events,['fetch','disconnect','disarm','sleep:16']);
    assert.deepEqual(r.offers,[]);assert.equal(r.records.length,1);
    assert.equal(r.records[0].failed,true);assert.equal(r.records[0].generation_current,true);
    assert.equal(r.records[0].offered_ns,undefined);assert.equal(r.requests.length,1);
  });
  test('retired cycle '+label+' records failure without disarming the current generation',async()=>{
    const r=await run(loop,policy,[{...row,afterFetch:s=>s.controlGeneration++}]);
    assert.deepEqual(r.events,['fetch','sleep:16']);assert.deepEqual(r.offers,[]);
    assert.equal(r.records[0].failed,true);assert.equal(r.records[0].generation_current,false);
    assert.equal(r.records[0].offered_ns,undefined);assert.equal(r.requests.length,1);
  });
}
