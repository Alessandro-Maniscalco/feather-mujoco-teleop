"""Exclusive HTTP document context; no actuator or source-clock authority."""
from dataclasses import dataclass
import os,re,threading,time

DOCUMENT_IDLE_NS=500_000_000
DOCUMENT=re.compile(r'[0-9a-f]{32}\Z')
def document_epoch(value):
    if type(value)is not str or DOCUMENT.fullmatch(value)is None:
        raise ValueError('explicit_browser_document_epoch_required')
    return value

@dataclass(frozen=True)
class BrowserRejoin:
    session: str
    owned_pid: int
    discovered_ns: int
    old_document: str
    new_document: str
    last_seen_ns: int
    requested_ns: int
    def __post_init__(self):
        document_epoch(self.old_document);document_epoch(self.new_document)
        if(type(self.session)is not str or not 1<=len(self.session)<=256
            or type(self.owned_pid)is not int or self.owned_pid<=0
            or any(type(v)is not int or v<0 for v in (self.discovered_ns,self.last_seen_ns,self.requested_ns))
            or self.old_document==self.new_document
            or not self.last_seen_ns+DOCUMENT_IDLE_NS<=self.requested_ns<=self.discovered_ns):
            raise ValueError('explicit_idle_owned_browser_rejoin_required')
    @property
    def role(self):return 'browser_document'

class BrowserDocumentLease:
    def __init__(self,session,emit,*,expected_document=None,pid=None):
        if type(session)is not str or not 1<=len(session)<=256 or not callable(emit):
            raise ValueError('explicit_document_notice_owner')
        if expected_document is not None:document_epoch(expected_document)
        self.session,self.emit,self.expected=session,emit,expected_document
        self.pid=os.getpid()if pid is None else pid
        if type(self.pid)is not int or self.pid<=0:raise ValueError('explicit_document_process')
        self.document=self.last_seen=self.pending=None
        self.lock=threading.Lock()
        self.counts=dict(accepted=0,busy=0,pending=0,wrong_expected=0,rejoins=0)
    def touch(self,value,now_ns=None):
        doc=document_epoch(value)
        if now_ns is not None and(type(now_ns)is not int or now_ns<0):raise ValueError('document_monotonic_time')
        # Only HTTP threads take this lock; the executor consumes an ordered
        # bounded FIFO and never waits on the server lock.
        with self.lock:
            if now_ns is None:now_ns=time.monotonic_ns()
            if self.last_seen is not None and now_ns<self.last_seen:
                raise ValueError('document_monotonic_time_regressed')
            if self.pending is not None:
                self.counts['pending']+=1;return False
            if self.document is None:
                if self.expected is not None and doc!=self.expected:
                    self.counts['wrong_expected']+=1;return False
                self.emit(dict(kind='bound',session=self.session,pid=self.pid,
                    document=doc,observed_ns=now_ns))
                self.document=doc;self.last_seen=now_ns;self.counts['accepted']+=1;return True
            if doc==self.document:
                self.last_seen=now_ns;self.counts['accepted']+=1;return True
            if now_ns-self.last_seen<DOCUMENT_IDLE_NS:
                self.counts['busy']+=1;return False
            self.emit(dict(kind='rejoin',session=self.session,pid=self.pid,
                old_document=self.document,new_document=doc,last_seen_ns=self.last_seen,
                requested_ns=now_ns))
            self.pending=doc;self.counts['rejoins']+=1
            return False
    def snapshot(self):
        with self.lock:
            return dict(document=self.document,last_seen_ns=self.last_seen,
                pending=self.pending,expected=self.expected,counts=dict(self.counts))
