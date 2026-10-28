// G4 qualification only. Preserve startup networking; omit unused CDP observation
// after exact page readiness. App networking and original drains are independent.
import fs from 'node:fs';
import path from 'node:path';
import crypto from 'node:crypto';
import {createRequire} from 'node:module';
import {pathToFileURL,fileURLToPath} from 'node:url';
const require=createRequire(import.meta.url),Module=require('node:module');
const digest=x=>crypto.createHash('sha256').update(x).digest('hex');
const HOOK='this._sessions.set(session, sessionInfo);\n        await Promise.all([\n          session.send("Network.enable"),';
const CAPTURE='__teleopG4CaptureNetworkSession';
const STRICT='"use strict";\n';
const need=(v,reason)=>{if(!v)throw Error('g4_network_observer:'+reason);};

export function observerBindings(entry,manifestPath=fileURLToPath(new URL('./g4_network_observer_dependencies.json',import.meta.url))) {
  const manifestRaw=fs.readFileSync(manifestPath),manifest=JSON.parse(manifestRaw);
  need(manifest.schema==='g4-playwright-network-intervention-dependencies-v1'&&Array.isArray(manifest.files)&&manifest.files.length>0&&manifest.files.length<=16,'dependency_manifest_shape');
  entry=fs.realpathSync(entry);const root=path.dirname(path.dirname(entry));
  need(entry===path.join(root,'playwright/index.mjs'),'reviewed_entry_layout');
  const seen=new Set(),files=manifest.files.map(row=>{
    need(row&&typeof row.relative==='string'&&/^(playwright|playwright-core)\/[A-Za-z0-9_./-]+$/.test(row.relative)&&!row.relative.split('/').includes('..')&&!seen.has(row.relative)&&/^[a-f0-9]{64}$/.test(row.sha256),'dependency_manifest_row');seen.add(row.relative);
    const file=fs.realpathSync(path.join(root,row.relative));need(file.startsWith(root+path.sep),'dependency_escape');
    const raw=fs.readFileSync(file);need(digest(raw)===row.sha256,'dependency_hash:'+row.relative);
    return {path:file,sha256:row.sha256,bytes:raw.length};
  });
  need(seen.has('playwright/index.mjs')&&seen.has('playwright-core/index.mjs')&&seen.has('playwright-core/lib/coreBundle.js'),'entry_and_compiled_dependency_required');
  const helper=fileURLToPath(import.meta.url);
  return {schema:manifest.schema,entry,core:path.join(root,'playwright-core/lib/coreBundle.js'),helper:{path:helper,sha256:digest(fs.readFileSync(helper))},manifest:{path:path.resolve(manifestPath),sha256:digest(manifestRaw)},files};
}

export class G4NetworkObserver {
  #session=null;#captures=0;#phase='loading';#error=null;#receipt=null;#binding;
  constructor(binding){this.#binding=binding;}
  fail(error){this.#phase='failed';this.#error=String(error).slice(0,256);throw error;}
  capture(session){
    try{need(['loading','ready_for_navigation'].includes(this.#phase)&&this.#captures===0&&session&&typeof session.send==='function','unexpected_or_multiple_owning_sessions');this.#captures=1;this.#session=session;}
    catch(error){this.fail(error);}
  }
  loaded(compiledSha){need(this.#phase==='loading','load_failed');this.#binding.compiled_sha256=compiledSha;this.#phase='ready_for_navigation';}
  async disableAfterReady(page){
    try{
      need(this.#phase==='ready_for_navigation'&&this.#captures===1&&this.#session,'one_initial_owning_session_required');
      const began=String(process.hrtime.bigint());let witness;
      const owned=await this.#session.send('Target.getTargetInfo',{});
      try{witness=await page.context().newCDPSession(page);const actual=await witness.send('Target.getTargetInfo',{});
        need(owned?.targetInfo?.type==='page'&&typeof owned.targetInfo.targetId==='string'&&owned.targetInfo.targetId&&actual?.targetInfo?.type==='page'&&actual.targetInfo.targetId===owned.targetInfo.targetId,'owning_page_target_mismatch');
      }finally{if(witness)await witness.detach();}
      await this.#session.send('Network.disable',{});
      this.#receipt={target_id:owned.targetInfo.targetId,request_ns:began,response_ns:String(process.hrtime.bigint())};
      this.#phase='disabled';return this.status();
    }catch(error){this.fail(error);}
  }
  assertActive(){need(this.#phase==='disabled'&&!this.#error,'policy_not_active:'+this.#phase);}
  close(){this.#session=null;if(this.#phase!=='failed')this.#phase='closed';}
  status(){return {policy:'g4_after_ready_omit_network_observer_v1',phase:this.#phase,captures:this.#captures,error:this.#error,receipt:this.#receipt,dependencies:this.#binding};}
}

export async function loadG4Playwright(entry,{manifestPath,importer=x=>import(x),moduleSystem=Module,cache=require.cache}={}) {
  const binding=observerBindings(entry,manifestPath),observer=new G4NetworkObserver(binding);
  need(!cache[binding.core],'compiled_dependency_already_loaded');
  const source=fs.readFileSync(binding.core,'utf8');
  need(digest(source)===binding.files.find(row=>row.path===binding.core)?.sha256,'compiled_dependency_hash_changed');
  need(source.startsWith(STRICT)&&source.split(HOOK).length===2&&!source.includes(CAPTURE),'unique_reviewed_hook_required');
  const compiled=source.replace(STRICT,STRICT+`const ${CAPTURE}=module.${CAPTURE};delete module.${CAPTURE};\n`)
    .replace(HOOK,`${CAPTURE}(session);\n        `+HOOK);
  const original=moduleSystem._extensions['.js'];let loads=0;
  const loader=(module,filename)=>{
    if(filename!==binding.core)return original(module,filename);
    need(++loads===1,'duplicate_compiled_dependency_load');
    Object.defineProperty(module,CAPTURE,{value:session=>observer.capture(session),configurable:true});
    try{module._compile(compiled,filename);}finally{delete module[CAPTURE];}
  };
  moduleSystem._extensions['.js']=loader;
  try{const api=await importer(pathToFileURL(binding.entry).href);need(loads===1&&api?.chromium,'reviewed_dependency_not_compiled_once');observer.loaded(digest(compiled));return {chromium:api.chromium,observer};}
  catch(error){observer.close();throw error;}
  finally{const unchanged=moduleSystem._extensions['.js']===loader;moduleSystem._extensions['.js']=original;need(unchanged,'loader_changed_during_import');}
}
