// Passive original acquired-input diagnostics for this exact Teleop origin.
(() => {
  if(globalThis.teleopDebug?.version===3)return;
  if (!['http://localhost:17890','http://127.0.0.1:17890'].includes(location.origin)) return;
  const observer = globalThis.teleopDebug = {version:3,inputs:[],inputSequence:0,inputDropped:0,errors:[],errorDropped:0,costs:[],costDropped:0};
  const originalNs=()=>String(BigInt(Math.floor(performance.now()*1e6)));
  const error=row=>{if(observer.errors.length<128)observer.errors.push(row);else observer.errorDropped++;};
  addEventListener('error',e=>error({kind:'error',original_ns:originalNs(),message:String(e.message),stack:String(e.error?.stack??'').slice(0,8192)}));
  addEventListener('unhandledrejection',e=>error({kind:'rejection',original_ns:originalNs(),message:String(e.reason).slice(0,8192)}));
  observer.install=(Client)=>{
    const original=Client.prototype.sample;
    Client.prototype.sample=function(input){
      let result,failure,failed=false;
      try{result=Reflect.apply(original,this,[input]);}catch(error){failed=true;failure=error;}
      const started=performance.now();
      const sequence=++observer.inputSequence;
      try {
        const row={sequence,observed_ns:originalNs(),client_stamp:structuredClone(this.snapshot?.().stamp??null),
          outcome:failed?'threw':'returned',input:structuredClone(input),...(failed?{error:String(failure).slice(0,8192)}:{})};
        if(observer.inputs.length<2048)observer.inputs.push(row);else observer.inputDropped++;
      } catch(cause) {observer.inputDropped++;error({kind:'observer',original_ns:originalNs(),message:String(cause).slice(0,8192)});}
      const elapsed=performance.now()-started;
      if(observer.costs.length<20000)observer.costs.push(elapsed);else observer.costDropped++;
      if(failed)throw failure;
      return result;
    };
    observer.installed_ns=originalNs();
  };
  void import('/control-client.mjs').then(({ControlClient})=>observer.install(ControlClient)).catch(cause=>error({kind:'observer_install',original_ns:originalNs(),message:String(cause).slice(0,8192)}));
})();
