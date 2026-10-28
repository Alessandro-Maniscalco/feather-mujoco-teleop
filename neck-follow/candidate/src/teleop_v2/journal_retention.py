"""Explicit app-local audit retention. No motion or network authority.

Legacy finite append journals remain the default. Only a disarmed owned entry
can configure the prospective streaming policy before constructing data owners.
Child processes receive journal handles, never this archive coordinator.
"""
import os,threading
from .shared_journal import SharedJournal
from .journal_archive import JournalArchive

POLICY='streamed-original-journals-v1'
_active=None

def configure(directory,**options):
 global _active
 if _active is not None:raise RuntimeError('one_original_journal_archive_per_owner')
 from .lifetime import ensure_owned_scope
 scope=ensure_owned_scope()
 if scope is None or scope.owner_pid!=os.getpid()or threading.get_native_id()!=os.getpid():raise RuntimeError('owned_disarmed_journal_configuration_required')
 _active=JournalArchive(directory,**options);return _active

def current():return _active

def finish():
 global _active
 if _active is None:return None
 archive=_active
 try:return archive.close()
 finally:_active=None

class StreamedJournal:
 is_streamed=True
 def __init__(self,archive,label,maximum_record_bytes):
  self.rolling=archive.rolling_root is not None;self.creator=os.getpid();self.creator_handle=True;self.closed=False;self.cached=None
  self.archive=str(archive.root);self.stream,self.ring=archive.register(label,archive.ring_capacity,maximum_record_bytes)
 def __getstate__(self):return dict(rolling=self.rolling,creator=self.creator,archive=self.archive,stream=self.stream,ring=self.ring)
 def __setstate__(self,state):
  self.__dict__.update(state);self.creator_handle=False;self.closed=False;self.cached=None
 def append(self,value):
  if self.closed:raise RuntimeError('closed_original_journal')
  return self.ring.append(value)
 def offer(self,raw):
  if self.closed:raise RuntimeError('closed_original_journal')
  return self.ring.offer(raw)
 def note_failure(self):
  # Idempotent health removal for an upstream bounded observer queue. This
  # cannot acknowledge or renew any input, frame or reference authority.
  if not self.closed:self.ring.store(80,1)
 def note_feedback_failure(self,count):
  if type(count)is not int or count<1:raise ValueError('original_feedback_failure_count')
  if not self.closed:
   self.ring.store(184,max(count,self.ring.load(184)));self.note_failure()
 def snapshot(self):
  if self.cached is not None:return self.cached
  if self.closed or os.getpid()!=self.creator or not self.creator_handle:raise RuntimeError('original_journal_creator_readback_required')
  if _active is None or str(_active.root)!=self.archive:raise RuntimeError('original_journal_archive_binding')
  self.cached=_active.seal(self.stream,source_quiescent=True);return self.cached
 def cancel_join_thread(self):pass
 def close(self):
  if self.closed:return
  if os.getpid()==self.creator and self.creator_handle:
   self.snapshot();_active.release_stream(self.stream)
  else:self.ring.close()
  self.closed=True

def make_journal(label,capacity_bytes,maximum_records,*,maximum_record_bytes=2048):
 if _active is None:return SharedJournal(capacity_bytes,maximum_records,maximum_record_bytes=maximum_record_bytes)
 return StreamedJournal(_active,label,maximum_record_bytes)
