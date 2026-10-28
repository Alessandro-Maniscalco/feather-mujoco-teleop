import assert from "node:assert/strict";
import fs from "node:fs";
import vm from "node:vm";
import {test}from "node:test";
const code=fs.readFileSync(new URL("quest_snapshot.js",import.meta.url),"utf8");
test("bounded drains and changed metadata preserve originals",()=>{
  let drained=0;const original={original_ns:"123456789012345",frame_id:9};
  const http={history:[],retirement:null,snapshot:()=>({ordinaryTransport:{failed:true,reason:'remote refused'}}),drainHistory:n=>{assert.equal(n,2048);return {start:0,end:0,dropped:0,rows:[]};}};
  const a={http,session:{bootstrap:{stamp:{session_epoch:"epoch"}}},frames:5,nsNow:()=>"999999999999999",errors:[],media:{events:[]},
    clocks:{exchanges:[{localReceived:"42",sourceReceived:"500"}],dropped:0},sessions:{generation:0},control:{snapshot:()=>({enabled:false})},
    view:{label:"Holding",renderer:{xr:{getSession:()=>null,isPresenting:false}}},
    drainFrameHistory:n=>{assert.equal(n,512);return {start:drained,end:++drained,dropped:0,rows:[original]};},
    drainFrameRequestHistory:n=>{assert.equal(n,512);return {rows:[],dropped:0};}};
  const o={inputs:[{sequence:1,input:{source_ns:"21"}}],errors:[],costs:[],inputSequence:1,inputDropped:0,errorDropped:0,costDropped:0};
  const context=vm.createContext({teleopCamera:a,teleopDebug:o,performance:{timeOrigin:1,now:()=>0},location:{href:"http://localhost:17890"},isSecureContext:true});
  const first=JSON.parse(vm.runInContext(code,context)),second=JSON.parse(vm.runInContext(code,context));
  assert.equal(first.frameHistory.rows[0].original_ns,original.original_ns);
  assert.equal(first.clocks.exchanges[0].localReceived,"42");assert.deepEqual(second.clocks.exchanges,[]);
  assert.equal(first.session.bootstrap.stamp.session_epoch,"epoch");assert.equal(second.session,undefined);
  assert.equal(first.input.rows[0].input.source_ns,"21");assert.deepEqual(second.input.rows,[]);
  assert.equal(first.state.enabled,false);assert.equal(second.state.enabled,false);
  assert.equal(first.transport.ordinaryTransport.reason,'remote refused');assert.equal(second.transport.ordinaryTransport.failed,true);
  a.clocks.dropped=4;assert.equal(JSON.parse(vm.runInContext(code,context)).clocks.dropped,4);
});
test("loading is read-only and explicit",()=>{
  const c=vm.createContext({location:{href:"http://localhost:17890"},document:{readyState:"loading"}});
  assert.equal(JSON.parse(vm.runInContext(code,c)).loading,true);
});

test("clock and session drains preserve originals beyond the former lifetime caps",async()=>{
  const {BoundedOriginalHistory}=await import(process.env.TELEOP_HISTORY_MODULE??new URL("../neck-follow/candidate/operator/camera/bounded-history.mjs",import.meta.url).href);
  const clocks=new BoundedOriginalHistory(512,'clock'),sessions=new BoundedOriginalHistory(128,'session');
  const a={http:null,session:{},frames:5,nsNow:()=>"1000",errors:[],media:{},control:{snapshot:()=>({enabled:false})},view:{label:'Holding',renderer:{xr:{getSession:()=>null,isPresenting:false}}},
    drainFrameHistory:()=>({rows:[],dropped:0}),drainFrameRequestHistory:()=>({rows:[],dropped:0}),
    drainClockHistory:n=>clocks.drain(n),drainSessionEvents:n=>sessions.drain(n),
    get clocks(){throw Error('legacy capped getter must not be used')},get sessions(){return {generation:0}}};
  const c=vm.createContext({teleopCamera:a,performance:{timeOrigin:1,now:()=>0},location:{href:'http://localhost:17890'},isSecureContext:true});
  const gotClocks=[],gotSessions=[];
  for(let batch=0;batch<8;batch++){
    for(let j=0;j<200;j++)clocks.push({localReceived:String(batch*200+j),sourceReceived:String(5000+batch*200+j)});
    for(let j=0;j<60;j++)sessions.push({kind:'event',observed_ns:String(batch*60+j)});
    const r=JSON.parse(vm.runInContext(code,c));
    gotClocks.push(...r.clocks.exchanges);gotSessions.push(...r.sessions.events);
    assert.equal(r.clocks.start,batch*200);assert.equal(r.clocks.end,(batch+1)*200);assert.equal(r.clocks.dropped,0);
    assert.equal(r.sessions.eventsStart,batch*60);assert.equal(r.sessions.eventsEnd,(batch+1)*60);assert.equal(r.sessions.eventsDropped,0);
  }
  assert.deepEqual(gotClocks.map(r=>r.localReceived),Array.from({length:1600},(_,i)=>String(i)));
  assert.deepEqual(gotSessions.map(r=>r.observed_ns),Array.from({length:480},(_,i)=>String(i)));
});
