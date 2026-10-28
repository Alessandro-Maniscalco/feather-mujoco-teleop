// Page-serialized G4 diagnostic. No authority, scheduling, or display decisions.
export function installRenderStages(view, now) {
  const cap=32, slowNs=50_000_000n;
  let active=null, closed=false;
  const restores=[], hooks={visible:false,render:false,setSize:false,isContextLost:false,getError:false};
  function stamp(state) {
    try { const value=now(); if(typeof value!=="bigint"||value<0n)throw Error("clock"); return value; }
    catch { state.clock_bad=true; return null; }
  }
  function hook(object, name, label) {
    try {
      if(!object) return;
      const original=object[name], own=Object.getOwnPropertyDescriptor(object,name);
      if(typeof original!=="function" || (own && !own.configurable))return;
      const wrapped=function(...args) {
        const state=active;
        if(!state)return Reflect.apply(original,this,args);
        let event=null;
        if(state.events.length<cap) {
          event={stage:label,begin_ns:stamp(state),end_ns:null};state.events.push(event);
        } else state.overflow=true;
        try {return Reflect.apply(original,this,args);}
        finally {if(event)event.end_ns=stamp(state);}
      };
      Object.defineProperty(object,name,{value:wrapped,writable:true,configurable:true,enumerable:own?.enumerable??false});
      restores.push(()=>{if(Object.getOwnPropertyDescriptor(object,name)?.value!==wrapped)return;
        if(own)Object.defineProperty(object,name,own);else delete object[name];});
      hooks[label]=true;
    } catch { /* observation unavailable; original behavior remains authoritative */ }
  }
  hook(view,"visible","visible");
  hook(view?.renderer,"render","render");
  hook(view?.renderer,"setSize","setSize");
  let gl=null;try {gl=view?.renderer?.getContext();} catch {}
  hook(gl,"isContextLost","isContextLost");
  hook(gl,"getError","getError");
  return {
    begin() {if(!closed)active={events:[],overflow:false,clock_bad:false};},
    cancel() {active=null;},
    finish(began,finished) {
      const state=active;active=null;
      if(!state)return null;
      try {
        if(typeof began!=="bigint"||typeof finished!=="bigint"||finished<began)state.clock_bad=true;
        else if(finished-began<slowNs)return null;
        for(const event of state.events)if(typeof event.begin_ns!=="bigint"||typeof event.end_ns!=="bigint"||
          event.end_ns<event.begin_ns||event.begin_ns<began||event.end_ns>finished)state.clock_bad=true;
        return {schema:"g4-render-stages-v1",threshold_ns:slowNs,capacity:cap,hooks:{...hooks},
          status:state.clock_bad?"clock_unavailable":state.overflow?"overflow":"observed",events:state.events};
      } catch {return {schema:"g4-render-stages-v1",status:"unavailable",events:[]};}
    },
    close() {active=null;closed=true;for(const restore of restores.reverse())try {restore();}catch{}},
  };
}
