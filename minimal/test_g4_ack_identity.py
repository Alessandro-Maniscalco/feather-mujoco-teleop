"""Keep original offer/ACK identity failures strict after producer order repair."""
import base64
from dataclasses import asdict, replace
import unittest

from read_g4_campaign import ActionEvidence
from teleop_v2.actions import WireAction, WireAck, encode_action, encode_ack, decode_action, decode_ack
from teleop_v2.domain import GenerationStamp


class OriginalAckIdentityTests(unittest.TestCase):
    def setUp(self):
        stamp = GenerationStamp("session", 4, 0, "config", "model", 0, 2)
        self.action = WireAction("tracking", "original", "robot", "operator", "left", stamp,
            1709, 59_741_500_000, "clock", True, 2, 38_691_400_000)
        self.ack = WireAck("tracking", "original", 1709, "robot", "operator", "left", True,
            "state_applied", 100_000_000_000, stamp, (4, 4))
        self.e = ActionEvidence(decode_action, decode_ack)

    def offer(self, action=None):
        return dict(kind="offer-receipt", packet=dict(kind="action",
            bytes=base64.b64encode(encode_action(action or self.action)).decode()))

    def received(self, ack=None):
        return dict(kind="ack-receipt", bytes=base64.b64encode(encode_ack(ack or self.ack)).decode(),
            received_ns=59_793_099_999, clientAdmitted=True)

    def owner(self):
        return dict(raw_hex=encode_action(self.action).hex(), ack=asdict(self.ack), ack_offered=True)

    def test_exact_original_identity_still_joins(self):
        self.e.consume(self.offer()); self.e.consume(self.received())
        self.assertEqual(self.e.owner_action(self.owner())[0], self.action)

    def test_ack_without_offer_is_immediate_failure(self):
        with self.assertRaisesRegex(ValueError, "retained_original_ack_without_offer"):
            self.e.consume(self.received())

    def test_owner_without_original_ack_is_failure(self):
        self.e.consume(self.offer())
        with self.assertRaisesRegex(ValueError, "accepted_owner_action_missing_raw_browser_ack"):
            self.e.owner_action(self.owner())

    def test_different_action_id_never_matches(self):
        self.e.consume(self.offer())
        with self.assertRaisesRegex(ValueError, "retained_original_ack_without_offer"):
            self.e.consume(self.received(replace(self.ack, action_id="corrupted")))

    def test_corrupted_channel_sequence_or_type_never_matches(self):
        for change in (dict(channel="right"), dict(sequence=1710), dict(action_type="release")):
            with self.subTest(change=change):
                e = ActionEvidence(decode_action, decode_ack); e.consume(self.offer())
                with self.assertRaisesRegex(ValueError, "offer_ack_original_identity_mismatch"):
                    e.consume(self.received(replace(self.ack, **change)))

    def test_corrupted_robot_participant_or_generation_never_matches_owner(self):
        changes = (dict(robot_id="other"), dict(participant_id="other"),
            dict(stamp=replace(self.ack.stamp, session_epoch="other")),
            dict(stamp=replace(self.ack.stamp, stop_generation=1)),
            dict(stamp=replace(self.ack.stamp, grab_generation=5), grab_generations=(5, 4)),
            dict(stamp=replace(self.ack.stamp, config_hash="other")),
            dict(stamp=replace(self.ack.stamp, model_hash="other")),
            dict(stamp=replace(self.ack.stamp, calibration_revision=3)))
        for change in changes:
            with self.subTest(change=change):
                e = ActionEvidence(decode_action, decode_ack); e.consume(self.offer())
                e.consume(self.received(replace(self.ack, **change)))
                with self.assertRaisesRegex(ValueError, "owner_ack_differs_from_exact_http_original_bytes"):
                    e.owner_action(self.owner())

    def test_duplicate_offer_before_or_after_ack_is_failure(self):
        for completed in (False, True):
            with self.subTest(completed=completed):
                e = ActionEvidence(decode_action, decode_ack); e.consume(self.offer())
                if completed: e.consume(self.received())
                with self.assertRaisesRegex(ValueError, "duplicate_retained_action_offer"):
                    e.consume(self.offer())

    def test_duplicate_ack_is_failure(self):
        self.e.consume(self.offer()); self.e.consume(self.received())
        with self.assertRaisesRegex(ValueError, "retained_original_ack_without_offer"):
            self.e.consume(self.received())

    def test_corrupted_original_offer_bytes_never_matches_owner(self):
        self.e.consume(self.offer(replace(self.action, source_time_ns=self.action.source_time_ns+1)))
        self.e.consume(self.received())
        with self.assertRaisesRegex(ValueError, "owner_offer_bytes_differ_from_http_original"):
            self.e.owner_action(self.owner())

    def test_unoffered_owner_ack_and_unadmitted_event_still_fail(self):
        self.e.consume(self.offer()); self.e.consume(self.received())
        with self.assertRaisesRegex(ValueError, "accepted_owner_ack_not_offered"):
            self.e.owner_action(dict(self.owner(), ack_offered=False))
        self.e.accepted[self.action.action_id]["client_admitted"] = False
        self.e.event_action_ids = frozenset({self.action.action_id})
        with self.assertRaisesRegex(ValueError, "event_or_fresh_grab_ack_not_admitted"):
            self.e.owner_action(self.owner())


if __name__ == "__main__":
    unittest.main()
