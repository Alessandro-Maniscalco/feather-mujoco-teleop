import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import crypto from 'node:crypto';
import zlib from 'node:zlib';
import {RollingBrowserOriginals} from './rolling_browser.mjs';
function fixture(){const root=fs.mkdtempSync(path.join(os.tmpdir(),'rolling-browser-'));const out=path.join(root,'browser');fs.mkdirSync(out);const evidence=path.join(root,'evidence');fs.mkdirSync(evidence);fs.writeFileSync(path.join(evidence,'validator.json'),JSON.stringify({original_ns:Number(process.hrtime.bigint())}));return {root,out,evidence};}
test('closed browser chunks preserve exact original bytes and identities',async()=>{
 const f=fixture();try{
  const writer=new RollingBrowserOriginals(f.out,f.evidence);const expected=[];
  for(let i=0;i<3;i++){
   const raw=Buffer.from(JSON.stringify({original_ns:String(2n**60n+BigInt(i)),sample:i})+'\n');expected.push(raw);await writer.write(raw);await writer.commit();
  }
  await writer.close();assert.equal(writer.index,3);
  const actual=[];
  for(let i=0;i<3;i++){
   const row=JSON.parse(fs.readFileSync(path.join(f.evidence,'browser',String(i).padStart(6,'0')+'.json')));
   const bytes=fs.readFileSync(path.join(f.out,row.name));assert.equal(row.bytes,bytes.length);assert.equal(row.records,1);assert.equal(row.first_sequence,i+1);assert.equal(row.last_sequence,i+1);
   assert.equal(row.sha256,crypto.createHash('sha256').update(bytes).digest('hex'));actual.push(zlib.gunzipSync(bytes));
  }
  assert.deepEqual(actual,expected);assert.equal(fs.readdirSync(f.out).some(n=>n.endsWith('.partial')),false);
  assert.equal(JSON.parse(fs.readFileSync(path.join(f.evidence,'browser/state.json'))).closed,true);
 }finally{fs.rmSync(f.root,{recursive:true,force:true});}
});
test('storage exhaustion rejects completion and preserves partial failure buffer',async()=>{
 const f=fixture();try{
  const writer=new RollingBrowserOriginals(f.out,f.evidence,1);await writer.write(crypto.randomBytes(8192));
  await assert.rejects(writer.close(),/storage_exhausted/);assert.equal(fs.readdirSync(f.out).some(n=>n.endsWith('.partial')),true);
  assert.equal(fs.readdirSync(path.join(f.evidence,'browser')).some(n=>/^\d{6}\.json$/.test(n)),false);
 }finally{fs.rmSync(f.root,{recursive:true,force:true});}
});
test('lag, freeze and restart remove acceptance without deleting originals',async()=>{
 const f=fixture();try{
  const writer=new RollingBrowserOriginals(f.out,f.evidence);await writer.write(Buffer.from('{"original":1}\n'));await writer.close();
  assert.throws(()=>new RollingBrowserOriginals(f.out,f.evidence),/new_run/);
  fs.writeFileSync(path.join(f.evidence,'failure.json'),'{}');writer.lastGuard=0n;assert.throws(()=>writer.guard(),/frozen/);
  fs.unlinkSync(path.join(f.evidence,'failure.json'));fs.writeFileSync(path.join(f.evidence,'validator.json'),JSON.stringify({original_ns:0}));writer.lastGuard=0n;assert.throws(()=>writer.guard(),/validator_stalled/);
  assert.equal(fs.readdirSync(f.out).length,1);
 }finally{fs.rmSync(f.root,{recursive:true,force:true});}
});
