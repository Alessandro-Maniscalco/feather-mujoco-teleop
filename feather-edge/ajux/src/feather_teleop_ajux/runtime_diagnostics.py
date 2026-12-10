"""Explicit bounded local diagnostics, never credentials or raw network packets.

Only approved numeric/control/model fields are emitted by callers. File I/O and
JSON encoding remain on TimingTrace's writer. Logging failure is visible but
cannot change control, watchdog or stopping decisions.
"""
import copy
from .timing import TimingTrace


class RuntimeDiagnostics:
    def __init__(self, directory=None, *, trace=None):
        self.trace=trace if trace is not None else TimingTrace('physical_runtime',path=directory)
        self.errors=0

    def record(self,event,identity=0,**fields):
        if getattr(self.trace,'thread',True) is None:return
        try:
            self.trace.record(event,identity,**copy.deepcopy(fields))
        except Exception:
            self.errors+=1

    def status(self):
        thread=getattr(self.trace,'thread',None)
        return dict(enabled=thread is not None,writer_alive=bool(thread and thread.is_alive()),
                    dropped=getattr(self.trace,'dropped',0),record_errors=self.errors)

    def close(self):
        try:self.trace.close()
        except Exception:self.errors+=1


def emit(owner,event,identity=0,**fields):
    diagnostics=getattr(owner,'diagnostics',None)
    if diagnostics is not None:
        try:diagnostics.record(event,identity,**fields)
        except Exception:owner._diagnostic_errors=getattr(owner,'_diagnostic_errors',0)+1
