"""Exact reconciliation on an isolated disk-backed row map.

Only an archive process may use this. No input, reference or motion authority.
SQLite heap limit is PROCESS LOCAL and must only be set in a dedicated process.
"""
import json,sqlite3
from .worker_archive import ArchiveReconciliation
NAMES=('accepted_without_receive','superseded_before_receive','received_despite_replacement','received_without_accepted','results_without_receive','pending_jobs')
def contribution(row):
 a,j,r,s=('accepted_job'in row,'job'in row,'result'in row,'superseded_by'in row)
 return tuple(map(int,(a and not j and not s,a and not j and s,j and s,j and not a,r and not j,j and not r)))
class Tracked(dict):
 def __init__(self,owner,identity,row):super().__init__(row);self.owner=owner;self.identity=identity
 def __setitem__(self,key,value):super().__setitem__(key,value);self.owner[self.identity]=self
class Rows:
 def __init__(self,path,*,max_pages=16384):
  self.db=sqlite3.connect(path);self.count=0;self.totals=[0]*len(NAMES)
  self.db.execute('PRAGMA page_size=4096');self.db.execute('PRAGMA journal_mode=DELETE');self.db.execute('PRAGMA synchronous=EXTRA');self.db.execute('PRAGMA cache_size=-2048');self.db.execute('PRAGMA mmap_size=0')
  self.heap=self.db.execute('PRAGMA hard_heap_limit=16777216').fetchone()[0]
  self.db.execute('PRAGMA max_page_count='+str(max_pages));self.db.execute('CREATE TABLE rows (identity TEXT PRIMARY KEY, value TEXT NOT NULL) WITHOUT ROWID');self.db.commit()
 def __len__(self):return self.count
 def __contains__(self,identity):return self.db.execute('SELECT 1 FROM rows WHERE identity=?',(identity,)).fetchone()is not None
 def __getitem__(self,identity):
  row=self.db.execute('SELECT value FROM rows WHERE identity=?',(identity,)).fetchone()
  if row is None:raise KeyError(identity)
  return Tracked(self,identity,json.loads(row[0]))
 def __setitem__(self,identity,row):
  raw=json.dumps(row,separators=(',',':'),allow_nan=False)
  if len(raw.encode())>3*16384+2048:raise ValueError('bounded_ledger_row_required')
  old=self.db.execute('SELECT value FROM rows WHERE identity=?',(identity,)).fetchone()
  before=contribution({}if old is None else json.loads(old[0]));after=contribution(row)
  self.db.execute('INSERT INTO rows VALUES (?,?) ON CONFLICT(identity) DO UPDATE SET value=excluded.value',(identity,raw))
  if old is None:self.count+=1
  self.totals=[a+c-b for a,b,c in zip(self.totals,before,after)]
 def values(self):
  for row in self.db.execute('SELECT value FROM rows'):yield json.loads(row[0])
 def durable(self):self.db.commit()
 def close(self):self.db.commit();self.db.close()
class DiskReconciliation(ArchiveReconciliation):
 def __init__(self,path,**options):
  super().__init__((1<<63)-1);self.rows=Rows(path,**options)
 def summary(self):return dict(identities=len(self.rows),errors=sorted(self.errors),overwrite_total=0 if self.last_accepted is None else self.last_accepted.get('overwrite_total'),**dict(zip(NAMES,self.rows.totals)))
