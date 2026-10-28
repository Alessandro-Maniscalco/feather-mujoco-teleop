// Bounded closed browser originals. No browser or robot authority.
import fs from 'node:fs';
import path from 'node:path';
import zlib from 'node:zlib';
import crypto from 'node:crypto';
import {once} from 'node:events';
import {pipeline} from 'node:stream/promises';
import {Transform} from 'node:stream';
function atomic(p,value) {
 const tmp=p+'.tmp', fd=fs.openSync(tmp,'w');
 try {fs.writeFileSync(fd,JSON.stringify(value)+'\n');fs.fsyncSync(fd);} finally {fs.closeSync(fd);}
 fs.renameSync(tmp,p);const dir=fs.openSync(path.dirname(p),'r');try {fs.fsyncSync(dir);} finally {fs.closeSync(dir);}
}
export class RollingBrowserOriginals {
 constructor(directory,root,limit=64*1024**2) {
  this.directory=directory;this.root=root;this.meta=path.join(root,'browser');fs.mkdirSync(this.meta,{recursive:true});
  this.limit=limit;this.total=0;this.index=0;this.records=0;this.raw=0;this.start=process.hrtime.bigint();this.lastGuard=0n;this.evicted=0;this.metadataBytes=0;
  if(fs.readdirSync(this.meta).some(name=>/^\d{6}\.json$/.test(name)))throw Error('rolling_restart_requires_new_run');
  this.guard();
 }
 guard() {
  const now=process.hrtime.bigint();if(now-this.lastGuard<100000000n)return;this.lastGuard=now;
  if(fs.existsSync(path.join(this.root,'failure.json')))throw Error('rolling_evidence_frozen');
  const storage=fs.statfsSync(this.directory);if(Number(storage.bavail)*Number(storage.bsize)<8*1024**3+16*1024**2)throw Error('rolling_browser_reserve_exhausted');
  const hp=path.join(this.root,'validator.json');const observed=fs.existsSync(hp)?BigInt(JSON.parse(fs.readFileSync(hp)).original_ns):this.start;
  if(now-observed>(fs.existsSync(hp)?10000000000n:20000000000n))throw Error('independent_validator_stalled');
  const ep=path.join(this.meta,'evicted.json');if(fs.existsSync(ep))this.evicted=JSON.parse(fs.readFileSync(ep)).bytes;
  atomic(path.join(this.meta,'state.json'),{schema:'rolling-producer-state-v1',original_ns:Number(now),closed:false});
 }
 open() {
  this.name=String(this.index).padStart(6,'0')+'.browser.jsonl.gz';this.started=process.hrtime.bigint();this.count=0;this.chunkRaw=0;this.bytes=0;
  this.file=fs.createWriteStream(path.join(this.directory,this.name+'.partial'),{flags:'wx'});this.gzip=zlib.createGzip({level:6});
  this.error=null;const archive=this;
  const limiter=new Transform({transform(chunk,_encoding,callback){
   if(archive.total+chunk.length-archive.evicted>archive.limit)return callback(Error('rolling_browser_storage_exhausted'));
   archive.bytes+=chunk.length;archive.total+=chunk.length;callback(null,chunk);
  }});
  this.completion=pipeline(this.gzip,limiter,this.file);this.completion.catch(e=>{this.error=e;});
 }
 async write(raw) {
  this.guard();if(!this.file)this.open();
  if(this.error)throw this.error;
  if(!this.gzip.write(raw))await once(this.gzip,'drain');
  this.count++;this.records++;this.chunkRaw+=raw.length;this.raw+=raw.length;
  if(process.hrtime.bigint()-this.started>=2000000000n || this.chunkRaw>=8*1024**2)await this.commit();
 }
 async commit() {
  if(!this.file)return;this.gzip.end();await this.completion;if(this.error)throw this.error;
  const tmp=path.join(this.directory,this.name+'.partial'),final=path.join(this.directory,this.name);
  const fd=fs.openSync(tmp,'r');try{fs.fsyncSync(fd);}finally{fs.closeSync(fd);}fs.renameSync(tmp,final);const directoryFd=fs.openSync(this.directory,'r');try{fs.fsyncSync(directoryFd);}finally{fs.closeSync(directoryFd);}
  const h=crypto.createHash('sha256');for await(const b of fs.createReadStream(final))h.update(b);
  const commit={index:this.index,stream:'browser',name:this.name,
   bytes:this.bytes,sha256:h.digest('hex'),records:this.count,raw_bytes:this.chunkRaw,last_sequence:this.records,
   first_sequence:this.records-this.count+1,closed_ns:Number(process.hrtime.bigint())};
  if(!Number.isSafeInteger(commit.closed_ns))throw Error('rolling_monotonic_integer_range');
  const metadata=Buffer.byteLength(JSON.stringify(commit)+'\n');if(this.metadataBytes+metadata>64*1024**2/3)throw Error('rolling_chunk_manifest_bound');
  atomic(path.join(this.meta,String(this.index).padStart(6,'0')+'.json'),commit);this.metadataBytes+=metadata;
  this.index++;this.file=null;
 }
 async close(error=null) {
  await this.commit();atomic(path.join(this.meta,'state.json'),{schema:'rolling-producer-state-v1',original_ns:Number(process.hrtime.bigint()),closed:true,error,chunks:this.index});
 }
}
