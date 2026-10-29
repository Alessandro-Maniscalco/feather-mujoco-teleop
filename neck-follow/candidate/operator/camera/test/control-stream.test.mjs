import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import {ControlHttp,clientHeaders} from '../control-http.mjs';
const fixtures=JSON.parse(fs.readFileSync(new URL('./control-wire-fixtures.json',import.meta.url)));
const original775=JSON.parse(fs.readFileSync(new URL('./fixtures/control-stream-original775.json',import.meta.url)));
const packet=name=>Uint8Array.from(Buffer.from(original775.packets[name]??fixtures.find(r=>r.name===name).bytes_b64,'base64'));
const flush=async()=>{for(let n=0;n<40;n++)await Promise.resolve();};
const sleep=ms=>new Promise(resolve=>setTimeout(resolve,ms));
function fixture(){
 const sockets=[],posts=[],failures=[];
 const factory=url=>{
  const socket={url,bufferedAmount:0,sent:[],closed:false,send(body){this.sent.push(JSON.parse(body));},close(){this.closed=true;}};
  sockets.push(socket);return socket;
 };
 const http=new ControlHttp({ordinaryLanes:1,streamFactory:factory,sessionEpoch:'exact-session',onFailure:e=>failures.push(e),fetcher:async(path,options={})=>{
  if(!options.method)return await new Promise(()=>{});
  posts.push({path,...options});return {ok:true,json:async()=>JSON.parse(options.body).map(()=>true)};
 }});
 const open=async()=>{http.start();const ws=sockets[0];ws.onopen();ws.onmessage({data:'{"ready":true}'});await flush();return ws;};
 const receipt=(ws,n,offered)=>ws.onmessage({data:JSON.stringify({request_id:n,offered})});
 return {http,sockets,posts,failures,open,receipt};
}

test('bounded stream sends next exact original without waiting for the previous receipt',async()=>{
 const f=fixture();try{
  const ws=await f.open();assert.match(ws.url,/^ws:\/\/127\.0\.0\.1:17890\/control-stream$/);
  assert.deepEqual(ws.sent[0].headers,{...clientHeaders,'X-Teleop-Session-Epoch':'exact-session'});
  for(const name of ['grip','b','head','body']){assert.equal(f.http.sendAction(packet(name)),true);await flush();}
  const offers=ws.sent.slice(1);assert.equal(offers.length,4);
  assert.equal(f.http.snapshot().delivered,0);assert.equal(f.http.history.filter(r=>r.kind==='offer-receipt').length,0);
  assert.deepEqual(offers.map(x=>x.request_id),[1,2,3,4]);
  assert.deepEqual(offers.flatMap(x=>x.packets.map(p=>p.bytes)),['grip','b','head','body'].map(n=>Buffer.from(packet(n)).toString('base64')));
  for(let n=1;n<=4;n++)f.receipt(ws,n,[true]);
  assert.equal(f.http.snapshot().delivered,4);assert.equal(f.http.history.filter(r=>r.kind==='request-timing').length,4);
  assert.equal(f.failures.length,0);
 }finally{f.http.close();}
});

test('stalled ordinary receipts leave independent HTTP Stop and polling usable',async()=>{
 const f=fixture();try{
  const ws=await f.open();f.http.sendAction(packet('body'));await flush();
  f.http.sendAction(packet('stop'),true);await flush();
  assert.equal(f.posts.length,1);assert.equal(f.posts[0].path,'/priority');
  f.receipt(ws,1,[true]);
  const joined=f.http.history.find(r=>r.kind==='request-timing'&&r.path==='/control-stream');
  assert.equal(joined.stream_request_id,1);assert.equal(joined.request_id,1);
  assert.deepEqual(JSON.parse(f.posts[0].body),[{kind:'action',bytes:Buffer.from(packet('stop')).toString('base64')}]);
  assert.equal(f.http.snapshot().delivered,2);assert.equal(ws.sent.length,2);
 }finally{f.http.close();}
});

test('eight unknown offers are bounded and ninth waits until the original receipt deadline',async()=>{
 const f=fixture();try{
  const ws=await f.open();for(let n=0;n<9;n++){f.http.sendAction(packet('body'));await flush();}
  assert.equal(ws.sent.length,9);assert.equal(ws.closed,false);assert.equal(f.http.snapshot().pendingActions,1);await sleep(1020);assert.equal(ws.closed,true);assert.ok(f.failures.length>=1);
  assert.equal(f.http.snapshot().delivered,0);assert.equal(f.http.sendAction(packet('body')),false);assert.equal(f.http.sendIntent(packet('intent')),false);
  assert.equal(f.http.history.filter(r=>r.kind==='delivery-failure').length,8);
  assert.equal(f.http.history.filter(r=>r.kind==='offer-receipt').length,0);assert.equal(f.posts.length,0);assert.equal(f.sockets.length,1);
  f.http.sendAction(packet('stop'),true);await flush();assert.equal(f.posts[0].path,'/priority');
 }finally{f.http.close();}
});

for(const mode of ['buffer','order','shape','death'])test('stream '+mode+' failure preserves unknown exact originals and fences ordinary only',async()=>{
 const f=fixture();try{
  const ws=await f.open();f.http.sendAction(packet('body'));await flush();
  if(mode==='buffer'){ws.bufferedAmount=65536;f.http.sendAction(packet('head'));await flush();assert.equal(ws.closed,false);await sleep(1020);}
  if(mode==='order')f.receipt(ws,2,[true]);
  if(mode==='shape')f.receipt(ws,1,[1]);
  if(mode==='death')ws.onclose();
  assert.equal(ws.closed,true);assert.equal(f.http.snapshot().delivered,0);assert.equal(f.http.history.filter(r=>r.kind==='offer-receipt').length,0);
  assert.ok(f.http.history.some(r=>r.kind==='delivery-failure'&&r.packets[0].bytes===Buffer.from(packet('body')).toString('base64')));
  assert.equal(f.http.sendAction(packet('body')),false);assert.equal(f.http.snapshot().ordinaryTransport.failed,true);assert.ok(f.http.snapshot().ordinaryTransport.reason);
 }finally{f.http.close();}
});

test('1000ms unconfirmed receipt deadline closes and cannot extend original input authority',async()=>{
 const f=fixture();try{
  const ws=await f.open();f.http.sendAction(packet('body'));await flush();await sleep(1020);
  assert.equal(ws.closed,true);assert.equal(f.http.snapshot().delivered,0);assert.equal(f.sockets.length,1);
  assert.ok(f.http.history.some(r=>r.kind==='delivery-failure'&&r.disposition==='unconfirmed_stream_delivery'));
 }finally{f.http.close();}
});

test('remote stream closure exposes its code and bounded reason to passive monitoring',async()=>{
 const f=fixture();try{
  const ws=await f.open();ws.onclose({code:1008,reason:'control stream refused: ordered_stream_request_identity'});
  assert.equal(f.http.snapshot().ordinaryTransport.reason,'Error: Control stream closed (1008): control stream refused: ordered_stream_request_identity');
  assert.equal(f.http.snapshot().ordinaryTransport.failed,true);
  assert.equal(f.http.sendAction(packet('body')),false);
  assert.equal(f.sockets.length,1);
 }finally{f.http.close();}
});

test('retirement accounts every pending original and ignores later stream receipts',async()=>{
 const f=fixture();const ws=await f.open();f.http.sendAction(packet('body'));await flush();f.http.close();
 const rows=f.http.history.filter(r=>r.kind==='delivery-failure');assert.equal(rows.length,1);assert.equal(rows[0].packets[0].bytes,Buffer.from(packet('body')).toString('base64'));
 f.receipt(ws,1,[true]);assert.equal(f.http.snapshot().delivered,0);assert.equal(f.http.history.filter(r=>r.kind==='delivery-failure').length,1);assert.equal(f.http.sendAction(packet('stop'),true),false);
});

test('retired owner never opens a second stream; a new owner has new explicit session headers',async()=>{
 const a=fixture();const first=await a.open();a.http.close();const b=fixture();try{
  const second=await b.open();assert.notEqual(first,second);assert.equal(a.sockets.length,1);assert.equal(b.sockets.length,1);assert.equal(first.closed,true);
 }finally{b.http.close();}
});

test('native offer refusal is evidence rather than a successful delivery or robot ACK',async()=>{
 const f=fixture();try{const ws=await f.open();f.http.sendAction(packet('body'));await flush();f.receipt(ws,1,[false]);assert.equal(f.http.snapshot().delivered,0);assert.equal(f.http.snapshot().offerLoss,1);assert.equal(f.failures.length,0);}finally{f.http.close();}
});


test('pending original bytes and socket bytes stay bounded independently of packet count',async()=>{
 const f=fixture();try{
  const ws=await f.open();let peak=0;
  for(let n=0;n<8&&!ws.closed;n++){
   for(let k=0;k<20;k++)f.http.sendAction(packet('grip'));
   await flush();peak=Math.max(peak,f.http.snapshot().stream.pendingBytes);
   assert.ok(f.http.snapshot().stream.pendingBytes<=65536);
  }
  assert.equal(ws.closed,false);assert.ok(f.http.snapshot().pendingActions<=32);assert.ok(f.http.snapshot().rejected>0);await sleep(1020);
  assert.equal(ws.closed,true);assert.ok(peak>0);assert.ok(ws.sent.slice(1).every(x=>JSON.stringify(x).length<=32767));
  assert.equal(f.http.snapshot().stream.pendingOffers,0);assert.equal(f.http.snapshot().stream.pendingBytes,0);
 }finally{f.http.close();}
});
