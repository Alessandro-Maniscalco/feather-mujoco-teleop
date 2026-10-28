"""Bounded original render receipts; never grants presentation or source freshness."""
from .rendering import RenderReceipt, FRAME_HANDOFF_HASH
POLICY = 'original-capture-receipts-window4-v1'
CAPACITY = 4

def _entry(value):
    if type(value) is not tuple or len(value) != 2:
        raise ValueError('capture_receipt_entry')
    receipt, submitted = value
    if type(receipt) is not RenderReceipt or type(submitted) is not int or submitted < receipt.render_finished_ns:
        raise ValueError('capture_receipt_original_submission')
    return receipt, submitted

def _ordered(entries):
    for old, new in zip(entries, entries[1:]):
        a, ta = old; b, tb = new
        ca, cb = a.capture, b.capture
        if (ca.reference.epoch != cb.reference.epoch or
                ca.reference.profile_hash != cb.reference.profile_hash or
                ca.model_hash != cb.model_hash or ca.mount_hash != cb.mount_hash or
                ca.source.clock_epoch != cb.source.clock_epoch or
                ca.reference.frame_id >= cb.reference.frame_id or
                ca.source.original >= cb.source.original or ta >= tb or
                (a.width, a.height) != (b.width, b.height)):
            raise ValueError('capture_receipt_order_or_context')

class CaptureReceiptWindow:
    def __init__(self):
        self.entries = ()
    def notice(self, receipt, submitted_ns):
        current = _entry((receipt, submitted_ns))
        entries = self.entries
        if entries and entries[-1][0].capture.reference.epoch != receipt.capture.reference.epoch:
            entries = ()
        entries = (*entries[-(CAPACITY-1):], current)
        _ordered(entries)
        self.entries = entries
        return dict(kind='capture', receipt=receipt, submitted_ns=submitted_ns,
                    handoff_hash=FRAME_HANDOFF_HASH, capture_receipt_policy=POLICY,
                    original_receipts=entries)

def notice_entries(event, *, require_window):
    if event.get('handoff_hash') != FRAME_HANDOFF_HASH:
        raise ValueError('invalid_typed_capture_receipt')
    if event.get('capture_receipt_policy') is None and not require_window:
        return (_entry((event['receipt'], event['submitted_ns'])),)
    if event.get('capture_receipt_policy') != POLICY:
        raise ValueError('capture_receipt_policy')
    entries = event.get('original_receipts')
    if type(entries) is not tuple or not 1 <= len(entries) <= CAPACITY:
        raise ValueError('capture_receipt_window_bound')
    entries = tuple(_entry(e) for e in entries)
    if entries[-1] != (event.get('receipt'), event.get('submitted_ns')):
        raise ValueError('capture_receipt_newest_changed')
    _ordered(entries)
    return entries
