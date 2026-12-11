// Bounded operator-host adapter. Robot protocol bytes and original times are
// never changed here. Priority Stop uses an independent HTTP sender.
import {readJson,writeJson,identity} from './control-wire.mjs';
import {latencyProfile} from './latency-profile.mjs';
import {CLIENT_BUNDLE,CLIENT_PROTOCOL} from './client-build.mjs';
const documentHeaders=epoch=>Object.freeze({'X-Teleop-Client-Bundle':CLIENT_BUNDLE,
  'X-Teleop-Client-Protocol':CLIENT_PROTOCOL,'X-Teleop-Document-Epoch':epoch});
export let DOCUMENT_EPOCH=globalThis.crypto.randomUUID().replaceAll('-','');
export let clientHeaders=documentHeaders(DOCUMENT_EPOCH);

// A retired preview can request a fresh server-side document lease without
// navigating away from immersive VR. Existing HTTP owners keep their headers.
export function renewPreviewDocument(){
  DOCUMENT_EPOCH=globalThis.crypto.randomUUID().replaceAll('-','');
  clientHeaders=documentHeaders(DOCUMENT_EPOCH);
}
export const controlHeaders=sessionEpoch=>sessionEpoch===undefined?clientHeaders:Object.freeze({...clientHeaders,'X-Teleop-Session-Epoch':identity(sessionEpoch)});
const base64=bytes=>btoa(String.fromCharCode(...bytes));
const bytes=text=>Uint8Array.from(atob(text),x=>x.charCodeAt(0));
const sleep=ms=>new Promise(resolve=>setTimeout(resolve,ms));

// Classify only network reads. HTTP refusals and invalid protocol messages
// still fail immediately. A missed read never renews a source or receipt.
export class TemporaryOperatorReadError extends Error {
  constructor(cause){super(cause.message,{cause});this.name=cause.name;}
}

export async function readOperatorResponse(read){
  try{return await read();}
  catch(error){
    if(['TypeError','AbortError','TimeoutError'].includes(error?.name))throw new TemporaryOperatorReadError(error);
    throw error;
  }
}

// Approved S13 ordinary receipt margin; never a motion lease or robot ACK.
export const ORDINARY_CONTROL_TIMEOUT_MS=1000;
// One ordered lane with finite original offers. Receipts never gate the next
// submission. Temporary credit pressure waits before dequeue; expired or
// invalid transport closes without retrying or redating original input.
class OrderedControlStream {
  #socket;#pending=new Map();#serial=0;#closed=false;#ready;#resolve;#reject;#startup;#pendingBytes=0;#creditWaiter=null;#creditPoll=null;#creditDeadline=null;#pendingBodyBytes;#receiptMs;
  constructor(factory,headers,onFailure,onFeedback,startupTimeoutMs=150,onAck,streamAcks=false,pendingBodyBytes=65536,profileName){
    this.#pendingBodyBytes=pendingBodyBytes;
    const profile=latencyProfile(profileName);this.#receiptMs=profile.receiptMs;
    if(profile.name!=='local-v1'?startupTimeoutMs!==2000:![150,350].includes(startupTimeoutMs))throw Error("Explicit startup-only deadline");
    this.onFailure=onFailure;
    this.#ready=new Promise((resolve,reject)=>{this.#resolve=resolve;this.#reject=reject;});
    // start() owns this promise immediately, even before the first offer.
    this.#ready.catch(()=>{});
    const url=new URL('/control-stream',globalThis.location?.href??'http://127.0.0.1:17890/');
    url.protocol=url.protocol==='https:'?'wss:':'ws:';
    this.#socket=factory(url.href);
    this.#startup=setTimeout(()=>this.#fail(Error('Control stream startup timeout')),startupTimeoutMs);
    this.#socket.onopen=()=>{if(!this.#closed)this.#socket.send(JSON.stringify({headers}));};
    this.#socket.onmessage=event=>{
      if(this.#closed)return;
      try{
        if(typeof event.data!=='string'||event.data.length>(streamAcks?32767:4096))throw Error('Bounded stream receipt');
        const value=JSON.parse(event.data);
        if(value.ready===true&&Object.keys(value).join(',')==='ready'&&this.#startup!==null){
          clearTimeout(this.#startup);this.#startup=null;this.#resolve();return;
        }
        if(this.#startup!==null||!(streamAcks?['acks,feedback,offered,request_id']:['offered,request_id','feedback,offered,request_id']).includes(Object.keys(value).sort().join(',')))throw Error('Stream receipt identity');
        const first=this.#pending.entries().next().value;
        if(!first||value.request_id!==first[0])throw Error('Ordered stream receipt');
        const pending=first[1];
        if(!Array.isArray(value.offered)||value.offered.length!==pending.count||value.offered.some(x=>typeof x!=='boolean'))throw Error('Stream offer receipt');
        if(value.feedback!==undefined&&value.feedback!==null&&(typeof value.feedback!=='string'||value.feedback.length>1600))throw Error('Bounded stream feedback');
        if(streamAcks){
          if(!Array.isArray(value.acks)||value.acks.length>16)throw Error('Bounded stream ACK count');
          // Validate the entire receipt before delivering any original. These
          // are transport bounds only; ControlClient owns all ACK admission.
          for(const ack of value.acks){
            if(!ack||Object.keys(ack).sort().join(',')!=='bytes,sender'||typeof ack.bytes!=='string'||ack.bytes.length>1600||ack.bytes.length<4)throw Error('Bounded stream ACK');
            identity(ack.sender);const raw=bytes(ack.bytes);
            if(raw.length<1||raw.length>1200||base64(raw)!==ack.bytes)throw Error('Bounded stream ACK original');
          }
        }
        // Record the fully validated offer receipt before its ACK callbacks.
        // A receipt can already contain the ACK for one of its own packets.
        // Keep the original callback acquisition times and raw byte order.
        pending.receipt(value.offered,first[0]);
        if(value.feedback!==undefined&&value.feedback!==null)onFeedback(value.feedback);
        if(streamAcks)for(const ack of value.acks)onAck(ack,'/control-stream');
        clearTimeout(pending.timer);this.#pending.delete(first[0]);this.#pendingBytes-=pending.bytes;this.#wakeCredit();
      }catch(error){this.#fail(error);}
    };
    this.#socket.onerror=()=>this.#fail(Error('Control stream transport failure'));
    this.#socket.onclose=event=>this.#fail(Error(`Control stream closed (${event?.code??'unknown'}): ${String(event?.reason??'').slice(0,123)}`));
  }
  #wakeCredit(){
    clearTimeout(this.#creditPoll);this.#creditPoll=null;
    const resolve=this.#creditWaiter;this.#creditWaiter=null;resolve?.();
  }
  async ready(){await this.#ready;if(this.#closed)throw Error('Retired ordinary stream');}
  canOffer(packets){
    if(this.#closed)throw Error('Retired ordinary stream');
    const size=JSON.stringify({request_id:this.#serial+1,packets}).length;
    if(size>32767)throw Error('Bounded ordinary stream message');
    const available=this.#pending.size<8&&this.#pendingBytes+size<=this.#pendingBodyBytes&&this.#socket.bufferedAmount+size<=65536;
    if(available){clearTimeout(this.#creditDeadline);this.#creditDeadline=null;}
    return available;
  }
  waitForCredit(){
    if(this.#closed)return Promise.resolve();
    if(this.#creditWaiter)throw Error('One ordinary credit waiter');
    // No input is removed from the FIFO/latest slots while credit is absent.
    // Receipt deadlines keep running; this local wait cannot renew any source.
    if(this.#creditDeadline===null)this.#creditDeadline=setTimeout(()=>this.#fail(Error('Ordinary stream credit timeout')),this.#receiptMs);
    return new Promise(resolve=>{
      this.#creditWaiter=resolve;
      // WebSocket has no bufferedamountlow event. Poll only during actual
      // socket backpressure; receipt/cancel wakes need no periodic polling.
      if(this.#socket.bufferedAmount>0)this.#creditPoll=setTimeout(()=>this.#wakeCredit(),2);
    });
  }
  #fail(error){
    if(this.#closed)return;this.#closed=true;clearTimeout(this.#startup);clearTimeout(this.#creditDeadline);this.#wakeCredit();this.#reject(error);
    for(const [id,pending]of this.#pending){clearTimeout(pending.timer);pending.failure(error,id);}
    this.#pending.clear();this.#pendingBytes=0;this.#socket.close();this.onFailure(error);
  }
  async offer(packets,receipt,failure){
    await this.#ready;if(this.#closed)throw Error('Retired ordinary stream');
    const request_id=++this.#serial,body=JSON.stringify({request_id,packets});
    if(body.length>32767||this.#pending.size>=8||this.#pendingBytes+body.length>this.#pendingBodyBytes||this.#socket.bufferedAmount+body.length>65536){
      const error=Error('Bounded ordinary stream capacity');error.stream_request_id=request_id;this.#fail(error);throw error;
    }
    const timer=setTimeout(()=>this.#fail(Error('Unconfirmed control stream receipt')),this.#receiptMs);
    this.#pending.set(request_id,{receipt,failure,count:packets.length,timer,bytes:body.length});
    this.#pendingBytes+=body.length;
    try{this.#socket.send(body);}catch(error){error.stream_request_id=request_id;this.#fail(error);throw error;}
    return request_id;
  }
  snapshot(){return {pendingOffers:this.#pending.size,pendingBytes:this.#pendingBytes,bufferedBytes:this.#socket.bufferedAmount,closed:this.#closed,waitingForCredit:this.#creditWaiter!==null};}
  close(){
    if(this.#closed)return;this.#closed=true;clearTimeout(this.#startup);clearTimeout(this.#creditDeadline);this.#wakeCredit();this.#reject(Error('Retired ordinary stream'));
    for(const [id,pending]of this.#pending){clearTimeout(pending.timer);pending.failure(Error('Retired unknown stream delivery'),id);}
    this.#pending.clear();this.#pendingBytes=0;this.#socket.close();
  }
}
export class ControlHttp {
  #actions=[];#poses=new Map();#priority=[];#closed=false;#started=false;#lastFeedback=null;
  #originals=new Map();#window=false;#compact=false;#retirement=null;#headers;
  #recoverTransientPolls;#sendWaiters=[];#priorityWaiters=[];#ordinaryLanes;#streamFactory;#stream;#ordinaryFailed=false;#ordinaryFailure=null;#startupTimeoutMs;#profile;#streamAcks=false;#pendingBodyBytes;#receiptRequesting=false;
  constructor({onAck,onFeedback,onFailure,intentWindowPolicy,intentWirePolicy,pendingBodyBytes,sessionEpoch,ordinaryLanes=3,streamFactory,streamStartupTimeoutMs=150,ackReturnPolicy,latencyProfileName,recoverTransientPolls=false,fetcher=(...args)=>globalThis.fetch(...args)}={}){
    if(![1,3].includes(ordinaryLanes))throw Error('Bounded ordinary HTTP lanes');
    if(streamFactory!==undefined&&(typeof streamFactory!=='function'||ordinaryLanes!==1))throw Error('One explicit ordinary stream');
    if(typeof recoverTransientPolls!=='boolean'||recoverTransientPolls&&streamFactory!==undefined)
      throw Error('Transient read recovery requires polled control');
    this.#recoverTransientPolls=recoverTransientPolls;
    this.#profile=latencyProfile(latencyProfileName);
    if(this.#profile.name!=='local-v1'?streamStartupTimeoutMs!==2000:![150,350].includes(streamStartupTimeoutMs))throw Error("Explicit startup-only deadline");
    if(ackReturnPolicy!==undefined&&(ackReturnPolicy!=='ordered-stream-receipts-v1'||streamFactory===undefined))throw Error('Explicit stream ACK return policy');
    if(pendingBodyBytes!==undefined&&(pendingBodyBytes!==131072||streamFactory===undefined))throw Error('Explicit cloud stream pending body budget');
    this.#pendingBodyBytes=pendingBodyBytes??65536;
    this.#streamAcks=ackReturnPolicy==='ordered-stream-receipts-v1';
    this.#startupTimeoutMs=streamStartupTimeoutMs;this.#streamFactory=streamFactory;
    this.#ordinaryLanes=ordinaryLanes;
    this.#headers=controlHeaders(sessionEpoch);
    if(intentWindowPolicy!==undefined&&intentWindowPolicy!=='original_browser_intent_window_v1')throw Error('Original intent window policy');
    this.#window=intentWindowPolicy==='original_browser_intent_window_v1';
    if(intentWirePolicy!==undefined&&(intentWirePolicy!=='compact_original_history_v1'||!this.#window||streamFactory===undefined))throw Error('Explicit compact stream original-window policy');
    this.#compact=intentWirePolicy==='compact_original_history_v1';
    this.onAck=onAck;this.onFeedback=onFeedback;this.onFailure=onFailure;this.fetcher=fetcher;
    this.counts={offered:0,rejected:0,delivered:0,offerLoss:0,requests:0,failures:0,poseReplacements:0,historyDropped:0,historyDrained:0};
    this.history=[];
  }
  #record(row){if(this.history.length<20000)this.history.push(row);else this.counts.historyDropped++;}
  drainHistory(limit=2048){
    if(!Number.isSafeInteger(limit)||limit<1||limit>4096)throw Error('Bounded diagnostic drain required');
    const rows=this.history.splice(0,limit),start=this.counts.historyDrained;this.counts.historyDrained+=rows.length;
    return {start,end:this.counts.historyDrained,rows,remaining:this.history.length,counts:{...this.counts}};
  }
  #wakeSender(priority){
    (priority?this.#priorityWaiters:this.#sendWaiters).shift()?.();
  }
  #waitForOffer(priority){
    // Empty-check and registration share one synchronous turn. An offer can
    // neither be lost between them nor create more than the3+1 lane waiters.
    return new Promise(resolve=>{
      if(this.#closed)resolve();else(priority?this.#priorityWaiters:this.#sendWaiters).push(resolve);
    });
  }
  sendAction(data,priority=false){
    if(this.#closed||(!priority&&this.#ordinaryFailed)||!(data instanceof Uint8Array)||data.length>1200)return false;
    const p={kind:'action',bytes:base64(data)};this.counts.offered++;
    if(priority){
      if(this.#priority.length>=8){
        this.counts.rejected++;this.#record({kind:'local-action-rejection',packet:p,priority:true,
          observed_ns:String(BigInt(Math.floor(performance.now()*1e6))),reason:'priority_capacity'});return false;
      }
      this.#priority.push(p);
    }
    else if(this.#actions.length<32)this.#actions.push(p);
    else {
      this.counts.rejected++;this.#record({kind:'local-action-rejection',packet:p,priority:false,
        observed_ns:String(BigInt(Math.floor(performance.now()*1e6))),reason:'action_capacity'});return false;
    }
    this.#wakeSender(priority);return true;
  }
  sendIntent(data){
    if(this.#ordinaryFailed||this.#closed||!(data instanceof Uint8Array)||data.length>1200)return false;
    const wire=readJson(data);if(!['left','right'].includes(wire.channel))throw Error('Intent side');
    const original=base64(data),old=this.#poses.get(wire.channel);
    const history=this.#window?this.#remember(wire,original):undefined;
    const p=this.#compact?{kind:'intent',encoding:'compact_original_history_v1',history}:{kind:'intent',bytes:original,...(history?{history}:{})};
    this.counts.offered++;
    if(old){this.counts.poseReplacements++;this.#record({kind:'pose-replacement',channel:wire.channel,old:old.bytes??old.history.at(-1),replacement:original});}
    this.#poses.set(wire.channel,p);this.#wakeSender(false);return true;
  }
  recordNumericalSample(data){
    if(this.#closed||!this.#window||!(data instanceof Uint8Array)||data.length>1200)return false;
    const wire=readJson(data);if(!['left','right'].includes(wire.channel))throw Error('Numerical sample side');
    const original=base64(data);this.#remember(wire,original);
    this.#record({kind:'history-only-sample',channel:wire.channel,bytes:original});
    return true;
  }
  #remember(wire,original){
      const key=JSON.stringify([...['robot_id','participant_id','channel','session_epoch','grab_generation','stop_generation','config_hash','model_hash',
        'scene_revision','calibration_revision','clock_epoch'].map(k=>String(wire[k])),wire.presented_frame.reference.epoch,wire.presented_frame.reference.profile_hash]);
      let rows=this.#originals.get(wire.channel)??[];const prior=rows.at(-1);
      if(prior?.key!==key)rows=[];
      else if(wire.sequence<=prior.sequence||wire.source_time_ns<=prior.source)throw Error('Original intent window order');
      rows.push({key,sequence:wire.sequence,source:wire.source_time_ns,bytes:original});
      rows=rows.filter(x=>wire.source_time_ns-x.source<=100000000n).slice(-3);
      this.#originals.set(wire.channel,rows);return rows.map(x=>x.bytes);
  }
  async #post(path,packets){
    const request_id=++this.counts.requests,started_ns=String(BigInt(Math.floor(performance.now()*1e6)));let valid_receipt=false;
    if(this.#stream&&path==='/control'){
      let completed=false;
      const finish=(offered,error,stream_request_id=null)=>{
        if(completed)return;completed=true;
        if(error){
          this.counts.failures++;
          this.#record({kind:'delivery-failure',request_id,stream_request_id,path:'/control-stream',packets,error:String(error),failed_ns:String(BigInt(Math.floor(performance.now()*1e6))),disposition:'unconfirmed_stream_delivery'});
        }else for(let i=0;i<packets.length;i++){
          this.counts[offered[i]?'delivered':'offerLoss']++;
          this.#record({kind:'offer-receipt',request_id,packet:packets[i],accepted:offered[i]});
        }
        this.#record({kind:'request-timing',request_id,stream_request_id,path:'/control-stream',packet_count:packets.length,started_ns,finished_ns:String(BigInt(Math.floor(performance.now()*1e6))),valid_receipt:!error});
      };
      try{const stream_request_id=await this.#stream.offer(packets,(offered,id)=>finish(offered,null,id),(error,id)=>finish(null,error,id));
        this.#record({kind:'stream-submission',request_id,stream_request_id,started_ns,packet_count:packets.length});}
      catch(error){finish(null,error,error.stream_request_id??null);throw error;}
      return;
    }
    try{
      const response=await this.fetcher(path,{method:'POST',headers:{'Content-Type':'application/octet-stream',...this.#headers},
        body:JSON.stringify(packets),signal:AbortSignal.timeout(path==='/priority'?this.#profile.priorityMs:this.#profile.receiptMs)});
      if(!response.ok)throw Error('Control HTTP refusal');
      const offered=await response.json();
      if(!Array.isArray(offered)||offered.length!==packets.length||offered.some(x=>typeof x!=='boolean'))throw Error('Control offer receipt');
      valid_receipt=true;
      for(let i=0;i<packets.length;i++){
        this.counts[offered[i]?'delivered':'offerLoss']++;
        this.#record({kind:'offer-receipt',request_id,packet:packets[i],accepted:offered[i]});
      }
    }catch(error){
      const timedOut=['AbortError','TimeoutError'].includes(error?.name);
      const intentTimeout=timedOut&&packets.every(p=>p.kind==='intent');
      const commandTimeout=timedOut&&packets.every(p=>{
        if(p.kind==='intent')return true;
        if(p.kind!=='action')return false;
        try{const a=readJson(bytes(p.bytes));return a.kind==='action'&&a.version===1n&&a.channel==='global'&&['head','body'].includes(a.action_type);}catch{return false;}
      });
      this.#record({kind:'delivery-failure',request_id,path,packets,error:String(error),
        failed_ns:String(BigInt(Math.floor(performance.now()*1e6))),
        disposition:intentTimeout?'unconfirmed_latest_intent_timeout':commandTimeout?'unconfirmed_latest_command_timeout':'failed_request'});
      if(intentTimeout||commandTimeout){
        // Pure latest pose/head/body commands grant no Enable, acquisition,
        // reset or health edge. A timeout has no known
        // delivery outcome. Keep its original evidence and permit newer input;
        // original200ms leases, feedback/video bounds and robot fences decide
        // authority. Never redeliver, ACK, redate or count this as delivered.
        this.counts.failures++;return;
      }
      throw error;
    }finally{
      this.#record({kind:'request-timing',request_id,path,packet_count:packets.length,started_ns,
        finished_ns:String(BigInt(Math.floor(performance.now()*1e6))),valid_receipt});
    }
  }
  async #sender(priority){
    while(!this.#closed&&(priority||!this.#ordinaryFailed)){
      if(!priority&&this.#stream){try{await this.#stream.ready();}catch{return;}}
      if(this.#closed||!priority&&this.#ordinaryFailed)return;
      let packets=[];
      if(priority){if(this.#priority.length)packets=[this.#priority.shift()];}
      else {
        // Two3-sample pose windows plus10max-sized actions stay below the
        // existing32KB HTTP body bound. Priority permission removal is separate.
        if(this.#ordinaryLanes===1){
          // One ordinary request leaves same-origin HTTP capacity for feedback,
          // the current+lookahead frame, clock exchange and independent Stop.
          // Fill its actual ASCII JSON body, preserving FIFO actions and exact
          // newest pose/history bytes under the bounded20-packet/unchanged32KiB caps.
          const poses=[...this.#poses.values()];let size=2;
          for(const p of poses)size+=JSON.stringify(p).length;
          if(poses.length)size+=poses.length-1;
          let actions=0;
          while(actions<this.#actions.length&&packets.length+poses.length<20){
            const added=JSON.stringify(this.#actions[actions]).length+(packets.length+poses.length?1:0);
            if(size+added>=(this.#stream?32700:32768))break;
            packets.push(this.#actions[actions++]);size+=added;
          }
          packets.push(...poses);
          if(packets.length&&this.#stream&&!this.#stream.canOffer(packets)){
            packets=[];poses.length=0;
            await this.#stream.waitForCredit();continue;
          }
          this.#actions.splice(0,actions);this.#poses.clear();
        }else{
          packets=this.#actions.splice(0,this.#window?10:14);
          for(const [side,p] of this.#poses){packets.push(p);this.#poses.delete(side);}
        }
      }
      if(!packets.length){await this.#waitForOffer(priority);continue;}
      try{await this.#post(priority?'/priority':'/control',packets);}
      catch(error){if(!(this.#stream&&!priority)){this.counts.failures++;this.onFailure?.(error);}}
    }
  }
  #receiveFeedback(encoded,path){
    const received=BigInt(Math.floor(performance.now()*1e6)),admitted=this.onFeedback?.('simulator',bytes(encoded),received);
    if(encoded!==this.#lastFeedback){
      this.#record({kind:'feedback-receipt',sender:'simulator',bytes:encoded,received_ns:String(received),clientAdmitted:admitted===true,path});
      this.#lastFeedback=encoded;
    }
  }
  #receiveAck(ack,path){
    const received=BigInt(Math.floor(performance.now()*1e6)),admitted=this.onAck?.(ack.sender,bytes(ack.bytes),received);
    this.#record({kind:'ack-receipt',sender:ack.sender,bytes:ack.bytes,received_ns:String(received),clientAdmitted:admitted===true,path});
  }
  async #poll(){
    let serial=0;
    while(!this.#closed){
      const poll_id=++serial,started_ns=String(BigInt(Math.floor(performance.now()*1e6)));
      try{
        const read=()=>this.fetcher('/control',{
          headers:this.#headers,cache:'no-store',signal:AbortSignal.timeout(this.#profile.receiptMs)});
        const response=await (this.#recoverTransientPolls?readOperatorResponse(read):read());
        if(!response.ok)throw Error('Control poll refusal');
        const data=await (this.#recoverTransientPolls?readOperatorResponse(()=>response.json()):response.json());
        if(data.failure||!Array.isArray(data.acks)||data.acks.length>64)throw Error('Control reader failure');
        if(this.#streamAcks&&data.acks.length)throw Error('One selected stream ACK consumer');
        if(this.#closed)return;
        for(const ack of data.acks)this.#receiveAck(ack,'/control');
        if(data.feedback!==null)this.#receiveFeedback(data.feedback,'/control');
      }catch(error){
        const sourceTimedOut=this.#stream&&['AbortError','TimeoutError'].includes(error?.name);
        const temporary=this.#recoverTransientPolls&&error instanceof TemporaryOperatorReadError;
        this.#record({kind:'poll-failure',poll_id,path:'/control',started_ns,
          failed_ns:String(BigInt(Math.floor(performance.now()*1e6))),
          error_name:String(error?.name??'Error'),error:String(error),disposition:temporary?'transient_preview_read':sourceTimedOut?'unconfirmed_feedback_poll_timeout':'notify_control_failure'});
        this.counts.failures++;if(!sourceTimedOut&&!temporary)this.onFailure?.(error);
      }
      await sleep(this.#recoverTransientPolls?15:4);
    }
  }
  start(){
    if(this.#started)throw Error('One control HTTP owner');this.#started=true;
    // Bounded overlap drains original action bursts without waiting for each
    // HTTP receipt. The gateway retains its sole native writer; robot sequence
    // and original-time fences decide reordered requests. Stop stays separate.
    try{if(this.#streamFactory)this.#stream=new OrderedControlStream(this.#streamFactory,this.#headers,error=>{
      this.#ordinaryFailed=true;this.#ordinaryFailure=String(error).slice(0,256);this.#wakeSender(false);this.onFailure?.(error);
    },encoded=>this.#receiveFeedback(encoded,'/control-stream'),this.#startupTimeoutMs,(ack,path)=>this.#receiveAck(ack,path),this.#streamAcks,this.#pendingBodyBytes,this.#profile.name);}catch(error){this.#ordinaryFailed=true;this.#ordinaryFailure=String(error).slice(0,256);this.onFailure?.(error);}
    for(let n=0;n<this.#ordinaryLanes;n++)void this.#sender(false);
    void this.#sender(true);void this.#poll();
  }
  async requestReceipts(){
    if(this.#closed||this.#ordinaryFailed||this.#receiptRequesting||!this.#streamAcks||!this.#stream||
      this.#actions.length||this.#poses.size||this.#priority.length||
      this.#stream.snapshot().pendingOffers||!this.#stream.canOffer([]))return false;
    // Passive original ACK collection: no input, pose, or authority renewal.
    this.#receiptRequesting=true;
    try{await this.#post('/control',[]);return true;}
    finally{this.#receiptRequesting=false;}
  }
  close(){
    if(this.#closed)return;
    this.#retirement={observed_ns:String(BigInt(Math.floor(performance.now()*1e6))),session_epoch:this.#headers['X-Teleop-Session-Epoch']??null,unsent_actions:this.#actions.slice(),unsent_priority:this.#priority.slice(),unsent_poses:[...this.#poses.values()]};
    this.#closed=true;this.#stream?.close();this.#actions=[];this.#poses.clear();this.#originals.clear();this.#priority=[];
    for(const resolve of [...this.#sendWaiters.splice(0),...this.#priorityWaiters.splice(0)])resolve();
  }
  get retirement(){return this.#retirement?structuredClone(this.#retirement):null;}
  snapshot(){return {...this.counts,pendingActions:this.#actions.length,pendingPoses:this.#poses.size,closed:this.#closed,...(this.#streamFactory?{ordinaryTransport:{policy:'ordered-websocket-v1',failed:this.#ordinaryFailed,reason:this.#ordinaryFailure,recovery:this.#ordinaryFailed?'Restart operator session':null}}:{}),...(this.#stream?{stream:this.#stream.snapshot()}: {})};}
}
export async function confirmClock(exchange,received,epoch,now,{fetcher=(...args)=>globalThis.fetch(...args),sessionEpoch,latencyProfileName}={}){
  const sent=now();
  const response=await readOperatorResponse(()=>fetcher('/clock-confirm',{method:'POST',headers:{'Content-Type':'application/octet-stream',...controlHeaders(sessionEpoch)},
    body:writeJson({kind:'confirm',nonce:exchange.nonce,clock_epoch:epoch,browser_received_ns:BigInt(received),browser_sent_ns:BigInt(sent)}),
    signal:AbortSignal.timeout(latencyProfile(latencyProfileName).clockMs)}));
  if(!response.ok)throw Error('Robot clock confirmation refused');
}


// One framed immutable packet at a time; existing decoders retain all capture,
// hash, epoch, source-time and freshness validation. No clock is rewritten.
export async function consumeFrameStream(body,onPacket,{current=()=>true,maxPacketBytes=4_194_304}={}){
  if(!body||typeof body.getReader!=='function'||typeof onPacket!=='function'||maxPacketBytes!==4_194_304)throw Error('Bounded frame stream callbacks');
  const reader=body.getReader(),header=new Uint8Array(4);let used=0,packet=null,position=0,offered=0;
  try{
    while(current()){
      const {value,done}=await reader.read();
      if(done){if(used||packet)throw Error('Truncated original frame stream');return {offered,ended:true};}
      if(!(value instanceof Uint8Array)||value.length>maxPacketBytes+4)throw Error('Bounded frame stream chunk');
      let offset=0;
      while(offset<value.length&&current()){
        if(packet===null){
          const count=Math.min(4-used,value.length-offset);header.set(value.subarray(offset,offset+count),used);used+=count;offset+=count;
          if(used<4)continue;
          const length=new DataView(header.buffer).getUint32(0);
          if(length<1||length>maxPacketBytes)throw Error('Bounded original frame length');
          packet=new Uint8Array(length);position=0;used=0;
        }
        const count=Math.min(packet.length-position,value.length-offset);packet.set(value.subarray(offset,offset+count),position);position+=count;offset+=count;
        if(position===packet.length){const original=packet;packet=null;position=0;if(current()){await onPacket(original);offered++;}}
      }
    }
    return {offered,retired:true};
  }finally{try{await reader.cancel();}finally{reader.releaseLock();}}
}
