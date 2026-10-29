import test from 'node:test';import assert from 'node:assert/strict';
import {latencyProfile} from '../latency-profile.mjs';
import {ControlHttp,confirmClock} from '../control-http.mjs';
import {CapturedStereo,ClockProof} from '../rgb-view.mjs';

test('explicit profiles preserve local defaults and reject incoherent startup',()=>{
 assert.deepEqual([latencyProfile().input,latencyProfile().video,latencyProfile().status,latencyProfile().receiptMs,latencyProfile().priorityMs,latencyProfile().clockMs],[200_000_000n,500_000_000n,250_000_000n,1000,150,150]);
 assert.equal(latencyProfile('wan-mujoco-v1').input,400_000_000n);
 assert.equal(latencyProfile('wan-mujoco-v2').input,500_000_000n);
 assert.equal(latencyProfile('wan-mujoco-v2').clockIdleMs,50);
 assert.throws(()=>new ControlHttp({latencyProfileName:'wan-mujoco-v2',streamStartupTimeoutMs:350}));
 const v2=new ControlHttp({latencyProfileName:'wan-mujoco-v2',streamStartupTimeoutMs:2000});v2.close();
 assert.throws(()=>latencyProfile('unknown'));
 assert.throws(()=>new ControlHttp({latencyProfileName:'wan-mujoco-v1',streamStartupTimeoutMs:350}));
 assert.throws(()=>new ControlHttp({streamStartupTimeoutMs:2000}));
 const h=new ControlHttp({latencyProfileName:'wan-mujoco-v1',streamStartupTimeoutMs:2000});h.close();
});

test('clock waits honor selected deadline without changing clock or input',async()=>{
 const fetcher=async (_path,{signal})=>new Promise((resolve,reject)=>{
  const timer=setTimeout(()=>resolve({ok:true}),180);
  signal.addEventListener('abort',()=>{clearTimeout(timer);reject(Error('timed out'));},{once:true});
 });
 const args=[{nonce:'n'},'1','epoch',()=>2n];
 await assert.rejects(confirmClock(...args,{fetcher}),/timed out/);
 await confirmClock(...args,{fetcher,latencyProfileName:'wan-mujoco-v1'});
 await confirmClock(...args,{fetcher,latencyProfileName:'wan-mujoco-v2'});
});

test('selected capture expiry never re-dates an original frame or extends proof',()=>{
 const I=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1],left=I.slice(),right=I.slice();left[3]=-.032;right[3]=.032;
 const reference={epoch:'e',frame_id:1,profile_hash:'profile'},source={clock_epoch:'robot',original_ns:'1000000000'};
 const intr={width:320,height:240,fx:225,fy:225,cx:160,cy:120};
 const capture={reference,source,model_hash:'model',mount_hash:'mount',left:intr,right:intr,left_world:left,right_world:right,wrists_world:[]};
 const f=new CapturedStereo({schema:'stereo-rgb-v1',capture,raster:{width:640,height:240}},
  {reference,original_ns:'1000000000',clock_epoch:'robot',width:640,height:240},{model:'model',mount:'mount',profile:'profile'});
 const proof=new ClockProof({epoch:'robot',localSent:'900000000',sourceReceived:'900000000',sourceSent:'900000000',localReceived:'900000000',lifetime:'2000000000',driftPpm:0});
 f.noteReceipt('1000000000');assert.equal(f.usable('1700000000',proof),false);
 assert.equal(f.usable('1700000000',proof,1_000_000_000n),true);
 assert.equal(f.validUntilNs('1700000000',proof,1_000_000_000n),2_000_000_000n);
 assert.equal(f.usable('2000000000',proof,1_000_000_000n),false);
 assert.throws(()=>f.usable('1700000000',proof,2_000_000_000n));
});

test('local receipt-only stream drain offers no motion or action input',async()=>{
 let ws;const http=new ControlHttp({sessionEpoch:'fixture',ordinaryLanes:1,ackReturnPolicy:'ordered-stream-receipts-v1',streamFactory:()=>ws={bufferedAmount:0,sent:[],send(value){this.sent.push(JSON.parse(value));},close(){}},fetcher:()=>new Promise(()=>{})});
 try{
  http.start();ws.onopen();ws.onmessage({data:'{"ready":true}'});await Promise.resolve();await Promise.resolve();
  assert.equal(await http.requestReceipts(),true);assert.deepEqual(ws.sent.at(-1).packets,[]);assert.equal(http.snapshot().offered,0);
  ws.onmessage({data:JSON.stringify({request_id:1,offered:[],feedback:null,acks:[]})});assert.equal(http.snapshot().delivered,0);assert.equal(http.snapshot().offered,0);
 }finally{http.close();}
});
