"""Owner-side Y gesture recognition; a request is never motor completion.

The action dispatcher supplies authenticated, ordered, original-clock samples.
This recognizer adds physical edge and continuous eligibility checks. It grants
no movement, resets no Stop latch, and invokes no actuator or blocking callback.
"""
from dataclasses import dataclass

from teleop_v2.domain import INPUT_LIFETIME_NS, SourceTime

DISABLE_HOLD_NS = 3_000_000_000
COMPLETED_RELEASE_POLICY = "completed_release_same_authority_v1"
OWNED_DISABLE_HOLD_POLICY = "owned_original_overlap_disable_hold_v1"


@dataclass(frozen=True)
class EnableDisableRequest:
    kind: str
    edge_generation: int
    edge_original_ns: int
    source_original_ns: int
    recognized_ns: int
    context: tuple


class YGesture:
    def __init__(self, *, release_policy=None, input_lifetime_ns=INPUT_LIFETIME_NS):
        if type(input_lifetime_ns)is not int or input_lifetime_ns not in (200_000_000,400_000_000,500_000_000):raise ValueError("explicit_y_input_lifetime_required")
        self.input_lifetime_ns=input_lifetime_ns
        if release_policy not in (None, COMPLETED_RELEASE_POLICY):
            raise ValueError("explicit_completed_y_release_policy_required")
        self.release_policy = release_policy
        self.context = None
        self.last_now_ns = 0
        self.released = False
        self.last = None
        self.mode = None
        self.press_received_ns = None

    def cancel(self):
        self.released = False
        self.mode = None
        self.press_received_ns = None

    def _context(self, context):
        if type(context) is not tuple or not context:
            raise ValueError('explicit_authority_context_required')
        if context != self.context:
            self.cancel()
            self.last = None
            self.context = context

    def _fresh(self,source, now_ns):
        return (type(source) is SourceTime and
                source.valid(now_ns, source.clock_epoch) and
                source.upper_age(now_ns) < self.input_lifetime_ns)

    def _time(self, now_ns):
        if type(now_ns) is not int or now_ns < self.last_now_ns:
            raise ValueError('monotonic_owner_time_required')
        self.last_now_ns = now_ns

    def tick(self, now_ns, *, context, eligible):
        self._time(now_ns)
        self._context(context)
        if (self.last is None or
                ((self.last['pressed'] or self.release_policy is None) and
                 not self._fresh(self.last['source'], now_ns)) or
                (not eligible and self.last['pressed'])):
            self.cancel()

    def update(self, *, pressed, edge_generation, edge, source, now_ns,
               context, enabled, eligible, continuous=True, prior_original_overlap=False):
        if (type(pressed) is not bool or type(enabled) is not bool or
                type(eligible) is not bool or type(continuous) is not bool or
                type(prior_original_overlap) is not bool or
                type(edge_generation) is not int or edge_generation < 0 or
                type(now_ns) is not int or now_ns < 0 or
                type(edge) is not SourceTime or type(source) is not SourceTime):
            raise ValueError('typed_original_y_sample_required')
        self._time(now_ns)
        self._context(context)
        prior = self.last
        # A duplicate is not a new acquisition and cannot renew a lease.
        if prior is not None and source.original <= prior['source'].original:
            return None
        valid = (self._fresh(source, now_ns) and
                 source.clock_epoch == edge.clock_epoch and
                 edge.valid(now_ns, source.clock_epoch) and
                 edge.original <= source.original and
                 edge.earliest_ns <= source.earliest_ns and
                 edge.latest_ns <= source.latest_ns)
        if prior is not None:
            valid &= source.clock_epoch == prior['source'].clock_epoch
            # Completed release is arming, not a live Y/hold authority.
            # Its context and next real edge still fence it independently.
            if ((prior['pressed'] or self.release_policy is None) and
                    not self._fresh(prior['source'], now_ns) and not (
                        prior_original_overlap and self.mode == 'disable_hold' and
                        pressed and prior['pressed'] and enabled and eligible and continuous and valid and
                        edge_generation == prior['generation'] and
                        edge.original == prior['edge_original_ns'])):
                self.cancel()
            new_edge = edge_generation != prior['generation']
            if new_edge:
                continuous &= (edge_generation == prior['generation'] + 1 and
                               pressed is not prior['pressed'] and
                               edge.original > prior['edge_original_ns'])
            else:
                continuous &= (pressed is prior['pressed'] and
                               edge.original == prior['edge_original_ns'])
        else:
            new_edge = True
        self.last = dict(pressed=pressed, generation=edge_generation,
                         edge_original_ns=edge.original, source=source)
        if not valid:
            self.cancel()
            return None
        if not pressed:
            # A fresh physical release is safe evidence even while operation
            # gates are unavailable. It grants no operation; the next fresh
            # press must independently pass every current eligibility gate.
            self.cancel()
            self.released = True
            return None
        if not eligible or not continuous:
            self.cancel()
            return None
        if new_edge:
            if not self.released:
                self.cancel()
                return None
            self.released = False
            self.press_received_ns = now_ns
            self.mode = 'disable_hold' if enabled else 'enable_used'
            if not enabled:
                return EnableDisableRequest('enable', edge_generation,
                    edge.original, source.original, now_ns, context)
        if self.mode != 'disable_hold':
            return None
        if not enabled:
            self.cancel()
            return None
        # Both the conservative original physical hold and the owner's own
        # elapsed observation must establish three continuous seconds.
        if (source.earliest_ns - edge.latest_ns < DISABLE_HOLD_NS or
                now_ns - self.press_received_ns < DISABLE_HOLD_NS):
            return None
        self.mode = 'disable_used'
        return EnableDisableRequest('disable', edge_generation, edge.original,
                                    source.original, now_ns, context)
