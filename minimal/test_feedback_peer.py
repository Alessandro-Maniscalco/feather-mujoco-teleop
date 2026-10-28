"""Peer evidence must occur after selected-side original feedback has expired."""
from g1_fault_readback import peer_after_feedback_expiry

def receipt():
 return dict(sides=['left'],last_delivered={'left':dict(field_times=[dict(earliest_ns=100)]*3)},deadline_ns=1_000_000_100)

def row(at,mode):return dict(original_ns=at,authority=[dict(group='right',mode=mode)])

def test_pre_expiry_pursuit_does_not_prove_independence():
 r=peer_after_feedback_expiry([row(200_000_100,'pursuit'),row(300_000_100,'braking')],receipt())
 assert r['samples']==1 and r['pursuit_samples']==0

def test_post_expiry_pursuit_has_exact_bounded_window():
 r=peer_after_feedback_expiry([row(250_000_100,'pursuit'),row(1_000_000_100,'pursuit')],receipt())
 assert r['samples']==r['pursuit_samples']==1

def test_missing_post_expiry_originals_cannot_supply_pursuit():
 r=peer_after_feedback_expiry([row(100,'pursuit')],receipt())
 assert r['samples']==r['pursuit_samples']==0
