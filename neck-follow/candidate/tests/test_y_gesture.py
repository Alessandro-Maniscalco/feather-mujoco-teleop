import unittest
from teleop_v2.y_gesture import YGesture
from teleop_v2.domain import SourceTime

MS = 1_000_000
CONTEXT = ('session-1', 'source-1', 0, 'model', 'config', 1)


class AcquiredY:
    def __init__(self, enabled=False):
        self.gesture = YGesture()
        self.time = 1000 * MS
        self.edge = self.time
        self.generation = 0
        self.pressed = False
        self.enabled = enabled
        self.context = CONTEXT

    def sample(self, advance_ms=50, pressed=None, *, eligible=True, width_ns=0,
               receipt_delay_ns=0):
        self.time += advance_ms * MS
        if pressed is not None and pressed != self.pressed:
            self.pressed = pressed
            self.generation += 1
            self.edge = self.time
        def source(original):
            return SourceTime('source-1', original - width_ns,
                              original + width_ns, self.time + 10_000 * MS,
                              original_ns=original)
        return self.gesture.update(pressed=self.pressed,
            edge_generation=self.generation, edge=source(self.edge),
            source=source(self.time), now_ns=self.time + receipt_delay_ns,
            context=self.context, enabled=self.enabled, eligible=eligible)


class GestureContract(unittest.TestCase):
    def test_held_startup_and_reconnect_never_enable(self):
        f = AcquiredY()
        self.assertIsNone(f.sample(pressed=True))
        for _ in range(70):
            self.assertIsNone(f.sample())
        f.sample(pressed=False)
        self.assertEqual(f.sample(pressed=True).kind, 'enable')
        f.context = ('session-2', *CONTEXT[1:])
        for _ in range(70):
            self.assertIsNone(f.sample())
        f.sample(pressed=False)
        self.assertEqual(f.sample(pressed=True).kind, 'enable')

    def test_enable_press_cannot_later_disable_and_release_never_enables(self):
        f = AcquiredY()
        f.sample()
        self.assertEqual(f.sample(pressed=True).kind, 'enable')
        f.enabled = True
        for _ in range(70):
            self.assertIsNone(f.sample())
        self.assertIsNone(f.sample(pressed=False))
        self.assertIsNone(f.sample(pressed=True))
        for _ in range(59):
            self.assertIsNone(f.sample())
        request = f.sample()
        self.assertEqual(request.kind, 'disable')
        self.assertEqual(request.source_original_ns - request.edge_original_ns,
                         3000 * MS)
        f.enabled = False
        for _ in range(10):
            self.assertIsNone(f.sample())
        self.assertIsNone(f.sample(pressed=False))
        self.assertEqual(f.sample(pressed=True).kind, 'enable')

    def test_threshold_uses_original_hold_and_owner_elapsed(self):
        for delay in (0, 100 * MS):
            with self.subTest(delay=delay):
                f = AcquiredY(True)
                f.sample()
                f.sample(pressed=True, receipt_delay_ns=delay)
                for _ in range(59):
                    self.assertIsNone(f.sample(receipt_delay_ns=delay))
                self.assertEqual(f.sample(receipt_delay_ns=delay).kind, 'disable')

    def test_clock_uncertainty_cannot_early_complete_hold(self):
        f = AcquiredY(True)
        f.sample(width_ns=MS, receipt_delay_ns=MS)
        f.sample(pressed=True, width_ns=MS, receipt_delay_ns=MS)
        for _ in range(60):
            self.assertIsNone(f.sample(width_ns=MS, receipt_delay_ns=MS))
        self.assertEqual(f.sample(width_ns=MS, receipt_delay_ns=MS).kind, 'disable')

    def test_interrupted_health_or_short_hold_requires_fresh_press(self):
        for interruption in ('release', 'health', 'focus', 'tracking', 'stop',
                             'session', 'calibration', 'clock'):
            with self.subTest(interruption=interruption):
                f = AcquiredY(True)
                f.sample()
                f.sample(pressed=True)
                for _ in range(59):
                    self.assertIsNone(f.sample())
                if interruption == 'release':
                    f.sample(pressed=False)
                elif interruption in ('health', 'focus', 'tracking'):
                    f.sample(eligible=False)
                else:
                    f.context = (interruption, *CONTEXT)
                    f.sample()
                for _ in range(70):
                    self.assertIsNone(f.sample())
                f.sample(pressed=False)
                self.assertIsNone(f.sample(pressed=True))
                for _ in range(59):
                    self.assertIsNone(f.sample())
                self.assertEqual(f.sample().kind, 'disable')

    def test_exact_200ms_gap_cancels_continuity(self):
        for gap in (200, 201, 500):
            with self.subTest(gap=gap):
                f = AcquiredY(True)
                f.sample()
                f.sample(pressed=True)
                self.assertIsNone(f.sample(advance_ms=gap))
                for _ in range(70):
                    self.assertIsNone(f.sample())

    def test_tick_expiry_cannot_finish_an_old_hold(self):
        f = AcquiredY(True)
        f.sample()
        f.sample(pressed=True)
        f.gesture.tick(f.time + 200 * MS, context=f.context, eligible=True)
        self.assertIsNone(f.sample(advance_ms=250))
        for _ in range(70):
            self.assertIsNone(f.sample())

    def test_skipped_press_edge_cannot_enable(self):
        f = AcquiredY()
        f.sample()
        f.generation += 2
        self.assertIsNone(f.sample(pressed=True))
        for _ in range(70):
            self.assertIsNone(f.sample())
        f.sample(pressed=False)
        self.assertEqual(f.sample(pressed=True).kind, 'enable')

    def test_late_held_sample_does_not_prove_observed_three_seconds(self):
        f = AcquiredY(True)
        f.sample()
        f.sample(advance_ms=10, pressed=True, receipt_delay_ns=150 * MS)
        self.assertIsNone(f.sample(advance_ms=190))
        for _ in range(56):
            self.assertIsNone(f.sample())
        self.assertIsNone(f.sample())
        self.assertIsNone(f.sample())
        self.assertIsNone(f.sample())
        self.assertEqual(f.sample(advance_ms=10).kind, 'disable')

    def test_regressing_owner_time_is_rejected(self):
        f = AcquiredY()
        f.sample(receipt_delay_ns=150 * MS)
        with self.assertRaisesRegex(ValueError, 'monotonic_owner_time'):
            f.sample()



if __name__ == '__main__':
    unittest.main()
