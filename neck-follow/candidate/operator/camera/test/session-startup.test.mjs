import assert from 'node:assert/strict';
import {readFile} from 'node:fs/promises';
import test from 'node:test';
import vm from 'node:vm';
import {readOperatorResponse} from '../control-http.mjs';

const app=await readFile(new URL('../app.mjs',import.meta.url),'utf8');
const source=app.slice(app.indexOf('async function fetchSession(){'),app.indexOf('\nlet session=await connectInitialSession('));
const valid={id:'original-owner'};
const unavailable={ok:false,status:503,json(){throw Error('Must not parse a 503 body');}};

function connect(responses,{expected=valid,visibilityState='visible',expectedEpoch}={}){
  const status={hidden:false,textContent:'Connecting to Feather…'};
  const calls=[];
  const context=vm.createContext({
    status,readOperatorResponse,
    document:{visibilityState},
    controlHeaders(epoch){assert.equal(epoch,expectedEpoch);return {epoch};},
    AbortSignal:{timeout(ms){
      assert.equal(ms,1000);
      return new AbortController().signal;
    }},
    async fetch(url,{signal,cache,headers}){
      assert.ok(url==='/session'||url==='/operator-ready');
      if(url==='/operator-ready')assert.equal(headers.epoch,expectedEpoch);
      assert.equal(cache,'no-store');
      assert.ok(signal instanceof AbortSignal);
      const reply=responses[calls.length];
      calls.push(url);
      return reply;
    },
    sessionIdentity(session){
      if(session!==expected)throw Error('Session build/schema mismatch');
    },
    setTimeout(callback,ms){
      assert.equal(ms,200);
      return setImmediate(callback);
    },
  });
  const result=new vm.Script(source+'\nconnectInitialSession(status)').runInContext(context);
  return {result,calls,status};
}

test('initial bootstrap retries HTTP, body and identity failures before accepting a session',async()=>{
  const {result,calls,status}=connect([
    unavailable,
    {ok:true,json:()=>Promise.reject(new DOMException('response body timed out','TimeoutError'))},
    {ok:true,json:async()=>({id:'stale-owner'})},
    {ok:true,json:async()=>valid},
  ]);
  assert.equal(await result,valid);
  assert.equal(calls.length,4);
  assert.equal(status.hidden,true);
});

test('initial bootstrap stops retrying and shows an actionable error when unavailable',async()=>{
  const {result,calls,status}=connect(Array(5).fill(unavailable));
  await assert.rejects(result,/Session unavailable \(503\)/);
  assert.equal(calls.length,5);
  assert.equal(status.hidden,false);
  assert.match(status.textContent,/Reload to try again/);
});

test('network preview waits for its document lease before connecting',async()=>{
  const expected={bootstrap:{browser_resume:true,stamp:{session_epoch:'rebuilt'}}};
  const session={ok:true,json:async()=>expected};
  const responses=Array.from({length:6},()=>[session,{status:409}]).flat();
  const {result,calls,status}=connect([...responses,session,{status:204}],{expected,expectedEpoch:'rebuilt'});
  assert.equal(await result,expected);
  assert.equal(calls.filter(url=>url==='/operator-ready').length,7);
  assert.equal(status.hidden,true);
});
