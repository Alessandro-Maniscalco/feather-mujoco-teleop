// Existing bounded diagnostic drains only; no input or permission methods.
function snapshotBrowser(){
  const a=globalThis.teleopCamera,o=globalThis.teleopDebug;
  if(!a)return JSON.stringify({loading:true,url:location.href,readyState:document.readyState});
  const http=[];
  if(o){
    o.httpOwners??=new Map();
    if(a.http&&!o.httpOwners.has(a.http))o.httpOwners.set(a.http,{first:performance.now(),retired:null,epoch:a.session?.bootstrap?.stamp?.session_epoch});
    for(const [h,record]of o.httpOwners){
      if(h!==a.http&&record.retired===null)record.retired=performance.now();
      http.push({epoch:record.epoch,retirement:h.retirement,...h.drainHistory(2048)});
      if(record.retired!==null&&performance.now()-record.retired>2000&&h.history.length===0)o.httpOwners.delete(h);
    }
    if(o.httpOwners.size>8)throw Error('Bounded diagnostic HTTP owner retention exceeded');
  }
  const frameHistory=a.drainFrameHistory(512),frameRequests=a.drainFrameRequestHistory(512);
  const xr=a.view.renderer.xr.getSession();
  const owner=a.control?.ownerState?.(BigInt(a.nsNow()),a.view.proof);
  const delta=globalThis.teleopDiagnosticDelta??={seen:{}};
  const changed=(key,value)=>{const text=JSON.stringify(value,(_,v)=>typeof v==='bigint'?v.toString():v);if(delta.seen[key]===text)return undefined;delta.seen[key]=text;return value;};
  let clockDelta;
  if(typeof a.drainClockHistory==='function'){
    const {rows,...receipt}=a.drainClockHistory(256);clockDelta={...receipt,exchanges:rows};
  }else{
    const clocks=a.clocks;delta.clockCount??=0;clockDelta={...clocks,start:delta.clockCount,exchanges:clocks.exchanges.slice(delta.clockCount)};delta.clockCount=clocks.exchanges.length;
  }
  const sessionDelta=a.sessions;
  if(typeof a.drainSessionEvents==='function'){
    const {rows,start,end,dropped}=a.drainSessionEvents(64);
    Object.assign(sessionDelta,{events:rows,eventsStart:start,eventsEnd:end,eventsDropped:dropped});
  }
  return JSON.stringify({diagnostic_schema:'teleop-browser-delta-v1',loading:false,url:location.href,page_time_origin_ms:performance.timeOrigin,original_ns:a.nsNow(),secure:isSecureContext,frames:a.frames,label:a.view.label,state:a.control?.snapshot(),owner,transport:a.http?.snapshot(),shown:a.shown,errors:changed('errors',a.errors),media:changed('media',a.media),session:changed('session',a.session),frame:a.view.frame?.capture(),xr:{presenting:a.view.renderer.xr.isPresenting,visibility:xr?.visibilityState??null,inputSources:xr?Array.from(xr.inputSources).map(s=>({handedness:s.handedness,profiles:s.profiles,mapping:s.gamepad?.mapping})):[]},frameHistory,frameRequests,clocks:clockDelta,sessions:changed('sessions',sessionDelta),interaction:a.view.interactionReceipt,input:o?{installed_ns:o.installed_ns,sequence:o.inputSequence,dropped:o.inputDropped,rows:o.inputs.splice(0,256),errors:o.errors.splice(0,128),errorDropped:o.errorDropped,cost_ms:o.costs.splice(0,20000),costDropped:o.costDropped}:null,http},(_,v)=>typeof v==='bigint'?v.toString():v);
}

snapshotBrowser();
