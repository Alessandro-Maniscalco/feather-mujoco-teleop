"""Exact original planner frames in rotated files. No control authority."""
from pathlib import Path
import hashlib,json,os
from .worker_archive import HEADER,MAX_RAW_BYTES,MAX_METADATA_BYTES
class Segments:
 def __init__(self,root,name,limit):
  if type(limit)is not int or limit<MAX_RAW_BYTES+MAX_METADATA_BYTES+8:raise ValueError('plan_segment_at_least_one_maximum_frame')
  self.root=Path(root);self.name=name;self.limit=limit;self.file=None;self.size=self.total=0;self.sha=None;self.segments=[]
 def write(self,data):
  if self.file is None or self.size+len(data)>self.limit:
   self.close();self.file=(self.root/f'{self.name}-{len(self.segments):06d}.bin').open('xb');self.sha=hashlib.sha256();self.size=0
  self.file.write(data);self.sha.update(data);self.size+=len(data);self.total+=len(data)
 def durable(self):
  if self.file is not None:self.file.flush();os.fsync(self.file.fileno())
 def close(self):
  if self.file is None:return
  self.durable();self.file.close();self.file=None;self.segments.append(dict(name=f'{self.name}-{len(self.segments):06d}.bin',bytes=self.size,sha256=self.sha.hexdigest()))
def encode(metadata,raw):
 if type(raw)is not bytes or len(raw)>MAX_RAW_BYTES:raise ValueError('bounded_original_plan_bytes')
 row={**metadata,'raw_sha256':hashlib.sha256(raw).hexdigest(),'raw_bytes':len(raw)};meta=json.dumps(row,sort_keys=True,separators=(',',':'),allow_nan=False).encode()
 if not 0<len(meta)<=MAX_METADATA_BYTES:raise ValueError('bounded_original_plan_metadata')
 body=HEADER.pack(len(meta))+meta+raw;return HEADER.pack(len(body))+body,row
def read_frames(root,segments):
 root=Path(root).resolve()
 for entry in segments:
  if (type(entry.get('bytes'))is not int or not 0<entry['bytes']<=2*1024**2
      or type(entry.get('sha256'))is not str or len(entry['sha256'])!=64):raise ValueError('bounded_plan_segment_binding')
  path=root/entry['name']
  if Path(entry['name']).name!=entry['name']or path.is_symlink()or path.resolve().parent!=root:raise ValueError('plan_segment_path')
  if path.stat().st_size!=entry['bytes']or hashlib.sha256(path.read_bytes()).hexdigest()!=entry['sha256']:raise ValueError('plan_segment_binding')
  with path.open('rb')as f:
   while prefix:=f.read(HEADER.size):
    if len(prefix)!=HEADER.size:raise ValueError('partial_original_plan_prefix')
    size=HEADER.unpack(prefix)[0]
    if not HEADER.size<size<=MAX_RAW_BYTES+MAX_METADATA_BYTES+HEADER.size:raise ValueError('original_plan_size')
    block=f.read(size)
    if len(block)!=size:raise ValueError('partial_original_plan_frame')
    length=HEADER.unpack_from(block)[0]
    if not 0<length<=MAX_METADATA_BYTES or length+HEADER.size>len(block):raise ValueError('original_plan_metadata_size')
    row=json.loads(block[HEADER.size:HEADER.size+length]);raw=block[HEADER.size+length:]
    if row['raw_bytes']!=len(raw)or row['raw_sha256']!=hashlib.sha256(raw).hexdigest():raise ValueError('original_plan_hash')
    yield row,raw

def read_archive(directory,stream):
 """Re-read exact originals with an independently bound, bounded manifest."""
 root=Path(directory).resolve()
 if stream not in ('worker','accepted'):raise ValueError('plan_original_stream')
 with (root/'recorder.json').open('rb')as file:raw=file.read(16385)
 if len(raw)>16384:raise ValueError('bounded_plan_recorder_summary')
 summary=json.loads(raw)
 if summary.get('schema')!=4 or summary.get('format')!='segmented-framed-json-and-exact-pickle-v1':raise ValueError('segmented_plan_format_required')
 binding=summary['segment_manifest'];path=root/'segments.json'
 if (binding.get('name')!='segments.json'or type(binding.get('bytes'))is not int
     or not 0<binding['bytes']<=131072 or path.is_symlink()):raise ValueError('bounded_plan_manifest_binding')
 with path.open('rb')as file:raw=file.read(131073)
 if len(raw)!=binding['bytes']or hashlib.sha256(raw).hexdigest()!=binding['sha256']:raise ValueError('plan_manifest_binding')
 rows=json.loads(raw)
 if set(rows)!= {'worker','accepted'}or any(type(v)is not list for v in rows.values()):raise ValueError('plan_manifest_streams')
 yield from read_frames(root,rows[stream])
