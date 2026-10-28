// One inert HTTP qualification of the final helper and the exact G4 drain body.
import fs from 'node:fs';import os from 'node:os';import path from 'node:path';import http from 'node:http';import vm from 'node:vm';import assert from 'node:assert/strict';import {createRequire} from 'node:module';import {fileURLToPath} from 'node:url';
import {loadG4Playwright} from './g4_network_observer.mjs';
const H=path.dirname(fileURLToPath(import.meta.url)),out=process.env.TELEOP_G4_OBSERVER_HTTP_OUTPUT||path.join(fs.mkdtempSync(path.join(os.tmpdir(),'teleop-g4-observer-http-')),'result.json');
const ENTRY=path.join(H,'../neck-follow/candidate/operator/preview/node_modules/playwright/index.mjs');
const require=createRequire(import.meta.url),Module=require('node:module'),loader=Module._extensions['.js'];
const started=performance.now(),report={schema:'g4-final-helper-inert-http-v1',started_utc:new Date().toISOString(),scope:'fixture originals only; no real owner, model, media, control authority or G4 admission',status:'Incomplete',server:{},writes:[]};
let browser,server,observer;
const save=()=>fs.writeFileSync(out,JSON.stringify(report,null,2)+'\n');
const body='{"acks":[],"feedback":null}';
const fixture=`
const now=()=>String(BigInt(Math.floor(performance.now()*1e6)));let serial=0,httpStart=0,frameStart=0,clockStart=0,sessionStart=0;
const httpRows=[],frameRows=[],clockRows=[],sessionRows=[];const drain=(rows,start,limit)=>{const taken=rows.splice(0,limit);return {start,end:start+taken.length,dropped:0,rows:taken};};
globalThis.teleopCamera={frames:4,view:{proof:{epoch:'fixture-clock'},frame:{capture:()=>({fixture:true,original_ns:now()})},interactionReceipt:{fixture:true}},nsNow:now,shown:{fixture:true},session:{bootstrap:{}},sessions:{fixture:true},errors:[],control:{snapshot:()=>({enabled:false,stopped:true})},
http:{snapshot:()=>({pendingActions:0,pendingPoses:0}),drainHistory(limit){const r=drain(httpRows,httpStart,limit);httpStart=r.end;return {...r,remaining:httpRows.length,counts:{historyDropped:0}};}},
drainFrameHistory(limit){const r=drain(frameRows,frameStart,limit);frameStart=r.end;return r;},drainFrameRequestHistory:()=>({start:0,end:0,dropped:0,rows:[]}),
drainClockHistory(limit){const r=drain(clockRows,clockStart,limit);clockStart=r.end;return r;},drainSessionEvents(limit){const r=drain(sessionRows,sessionStart,limit);sessionStart=r.end;return r;}};
globalThis.qualification={start:null,phase:'disabled',samples:[],markers:[],bindings:[],draws:[],captures:[],errors:[]};
globalThis.batch=async count=>{for(let n=0;n<count;n++){const r=await fetch('/feedback',{cache:'no-store',signal:AbortSignal.timeout(250)});const data=await r.json();if(r.status!==200||JSON.stringify(data)!=='${body}'||Number(r.headers.get('X-Probe-Sequence'))!==serial+1)throw Error('fixture_feedback');serial++;httpRows.push({kind:'feedback-receipt',sequence:serial,bytes:btoa(JSON.stringify(data)),received_ns:now()});}frameRows.push({sequence:serial,received_ns:now(),fixture:true});clockRows.push({sequence:serial,original_ns:now(),fixture:true});return serial;};
globalThis.moduleReady=true;`;
const payloads={'/':['<!doctype html><link rel="icon" href="data:,"><script type="module" src="/fixture.mjs"></script>','text/html',200],'/fixture.mjs':[fixture,'text/javascript',200],'/late.mjs':['export const ready="late-module";','text/javascript',200],'/expected-error':['expected-http-failure','text/plain',503],'/feedback':[body,'application/json',200]};
try{
 const api=await loadG4Playwright(ENTRY);observer=api.observer;assert.equal(Module._extensions['.js'],loader);report.loader_restored=true;
 server=http.createServer((req,res)=>{const name=new URL(req.url,'http://127.0.0.1').pathname,row=report.server[name]??={requests:0,finished:0,bytes:0,incomplete:0};row.requests++;const p=payloads[name]??['unexpected','text/plain',404];let finished=false;res.writeHead(p[2],{'Content-Type':p[1],'Content-Length':Buffer.byteLength(p[0]),'Cache-Control':'no-store','X-Probe-Sequence':row.requests});res.on('finish',()=>{finished=true;row.finished++;row.bytes+=Buffer.byteLength(p[0]);});res.on('close',()=>{if(!finished)row.incomplete++;});res.end(p[0]);});
 await new Promise((resolve,reject)=>{server.once('error',reject);server.listen(0,'127.0.0.1',resolve);});
 browser=await api.chromium.launch({headless:true,executablePath:'/home/alessandro/.cache/ms-playwright/chromium-1243/chrome-linux64/chrome',args:['--no-sandbox','--disable-gpu','--disable-background-networking']});
 const page=await browser.newPage();let requests=0;report.pageerrors=[];page.on('request',()=>requests++);page.on('pageerror',e=>report.pageerrors.push(String(e)));
 const response=await page.goto('http://127.0.0.1:'+server.address().port+'/');assert.equal(response.status(),200);
 await page.waitForFunction(()=>globalThis.moduleReady&&teleopCamera.frames>=4&&teleopCamera.view.proof);assert.ok(requests>=2);report.startup_requests=requests;
 report.policy=await observer.disableAfterReady(page);observer.assertActive();const stoppedRequests=requests;
 assert.equal(await page.evaluate(async()=> (await import('/late.mjs')).ready),'late-module');
 assert.deepEqual(await page.evaluate(async()=>{const r=await fetch('/expected-error',{signal:AbortSignal.timeout(250)});return {status:r.status,body:await r.text()};}),{status:503,body:'expected-http-failure'});
 await page.evaluate(()=>setTimeout(()=>{throw Error('expected-g4-helper-pageerror');},0));await page.waitForTimeout(20);assert.equal(report.pageerrors.length,1);assert.match(report.pageerrors[0],/expected-g4-helper-pageerror/);
 const source=fs.readFileSync(path.join(H,'g4_browser.mjs'),'utf8'),begin=source.indexOf('  const observe ='),end=source.indexOf('  const sleep =',begin);
 const outer=vm.createContext({networkObserver:observer,memoryObserver:null,page,process,expectedClockStart:0,expectedSessionStart:0,expectedHttpStart:0,rolling:false,writeOriginal:async row=>report.writes.push(JSON.stringify(row)),retainMotionMarkers(){},originalMotionMarkers:new Map(),absorbHttp(){}});
 vm.runInContext(source.slice(begin,end)+'globalThis.runObserve=observe;',outer);
 for(let batch=0;batch<20;batch++){assert.equal(await page.evaluate(()=>globalThis.batch(100)),100*(batch+1));await outer.runObserve();}
 const rows=report.writes.flatMap(raw=>JSON.parse(raw).http.rows);assert.equal(rows.length,2000);for(let i=0;i<rows.length;i++){assert.equal(rows[i].sequence,i+1);assert.equal(Buffer.from(rows[i].bytes,'base64').toString(),body);assert.match(rows[i].received_ns,/^\d+$/);}
 assert.equal(report.writes.flatMap(raw=>JSON.parse(raw).clocks.rows).length,20);assert.equal(report.writes.flatMap(raw=>JSON.parse(raw).frameHistory.rows).length,20);
 assert.equal(requests,stoppedRequests);assert.equal(report.server['/feedback'].finished,2000);assert.equal(report.server['/feedback'].bytes,54000);assert.ok(Object.values(report.server).every(x=>x.requests===x.finished&&x.incomplete===0));
 report.feedback_requests=2000;report.feedback_bytes=54000;report.post_policy_public_requests=requests-stoppedRequests;report.original_http_rows=rows.length;report.original_clock_rows=20;report.original_frame_rows=20;report.status='complete';
}catch(error){report.status='failed';report.error=String(error);report.stack=error.stack;}
finally{if(browser){await browser.close().catch(e=>{report.browser_close_error=String(e);report.status='failed';});report.browser_closed=true;}observer?.close();report.observer=observer?.status();if(server){server.closeAllConnections();await new Promise(r=>server.close(r));report.server_closed=true;}report.wall_s=(performance.now()-started)/1000;save();}
console.log(JSON.stringify({...report,writes:report.writes.length,observer:report.observer?.phase}));if(report.status!=='complete')process.exitCode=1;
