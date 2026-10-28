"""Focused offline controls for source-evidence attribution to a moving window."""
import copy
import json
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import read_endurance as reader


class EnduranceWindowJoinTests(unittest.TestCase):
    def setUp(self):
        self.origin = 1_000_000_000_000
        self.inputs = [dict(source_ns=str(self.origin + second * 1_000_000_000)) for second in range(1, 30)]
        self.goals = {side: [dict(sequence=i, source_original_ns=self.origin + (i + 1) * 1_000_000_000)
                             for i in range(10)] for side in ('left', 'right')}
        self.witnesses = []
        for side in ('left', 'right'):
            for i, goal in enumerate(self.goals[side]):
                self.witnesses.append(dict(sequence=goal['sequence'], side=side,
                    source_original_ns=goal['source_original_ns'], source_time_ns=goal['source_original_ns'],
                    presented_ns=goal['source_original_ns'], frame_reference=['epoch', i + 1, 'profile'], exact_draw_capture_original_freshness=True,
                    state_presentation_witness=True, measured_geometry_binding=True))
        self.draws = [dict(finished_ns=self.origin + i * 1_000_000_000, displayed=True,
                           reference=json.dumps(['epoch', i, 'profile'])) for i in range(1, 30)]
        self.capture_rows = [dict(received_ns=self.origin + i * 1_000_000_000,
            frame_reference=json.loads(row['reference'])) for i, row in enumerate(self.draws, 1)]
        self.collision_bindings = [dict(owner_cycle_index=i, physics_revision=100 + i,
            collision_sample_revision=99 + i, collision_sample_ns=1_000 + i, accepted=True)
            for i in (10, 11)]
        self.source_identity = dict(manifest_sha256='manifest-sha', source_files_sha256={'reader.py': 'source-sha'},
            course_sha256='course-sha', configuration_identity='configuration', model_identity='model')

    def audit(self, **changes):
        values = dict(begin=0, end=30, origin_ns=self.origin, inputs=self.inputs, goals=self.goals,
            witnesses=self.witnesses, draws=self.draws, capture_rows=self.capture_rows,
            cycle_indexes=[10, 11], collision_bindings=self.collision_bindings,
            source_identity=self.source_identity, source_identity_ok=True, mapping_ok=True,
            witness_ok=True, media_ok=True, collision_ok=True)
        values.update(changes)
        return reader.window_evidence_joins(**values)

    def test_complete_original_window_joins_every_evidence_stream(self):
        checks, evidence = self.audit()
        self.assertTrue(all(checks.values()))
        self.assertEqual(len(evidence['admitted_controls']['left']), 10)
        self.assertEqual(len(evidence['witnessed_controls']['right']), 10)
        self.assertEqual(len(evidence['supported_collision_cycles']), 2)
        self.assertEqual(evidence['source_identity'], self.source_identity)

    def test_raw_action_and_boundary_event_projections_feed_window_join(self):
        wire_by_raw = {}; actions = []
        for side_index, side in enumerate(('left', 'right')):
            for goal in self.goals[side]:
                wire = SimpleNamespace(sequence=goal['sequence'], channel=side,
                    source_time_ns=goal['source_original_ns'], frame_epoch='epoch',
                    presented_ns=goal['source_original_ns'], frame_id=goal['sequence'] + 1, profile_hash='profile')
                raw = bytes((side_index, goal['sequence']))
                wire_by_raw[raw] = wire
                actions.append(dict(kind='intent', admitted=True, raw_hex=raw.hex()))
        with patch('teleop_v2.transport.decode_intent', side_effect=lambda raw: wire_by_raw[raw]):
            projected_witnesses = reader.project_intent_witnesses(actions, self.goals)
            reordered = reader.project_intent_witnesses(list(reversed(actions)), self.goals)

        samples = [dict(owner_cycle_index=i, physics_revision=100 + i,
                        flags=dict(owner_support_enabled=True)) for i in (10, 11)]
        boundaries = [[109, 0, 5, 110, 10], [110, 10, 15, 111, 20]]
        events = [dict(kind='minimal_collision_sample', revision=i, sample_ns=i * 10) for i in (109, 110)]
        projected_collisions = reader.project_collision_bindings(samples, boundaries, events)
        checks, _ = self.audit(witnesses=projected_witnesses, collision_bindings=projected_collisions,
                               cycle_indexes=[10, 11])
        self.assertTrue(checks['every_admitted_control_has_original_acquisition'])
        self.assertTrue(checks['every_supported_cycle_joins_collision_evidence'])
        checks, _ = self.audit(witnesses=reordered, collision_bindings=projected_collisions,
                               cycle_indexes=[10, 11])
        self.assertFalse(checks['every_admitted_control_has_original_acquisition'])
        incomplete_collisions = reader.project_collision_bindings(samples, boundaries, events[:1])
        checks, _ = self.audit(witnesses=projected_witnesses, collision_bindings=incomplete_collisions,
                               cycle_indexes=[10, 11])
        self.assertFalse(checks['every_supported_cycle_joins_collision_evidence'])

    def test_control_frame_in_another_window_does_not_join_this_window(self):
        witnesses = copy.deepcopy(self.witnesses)
        other_frame = ['epoch', 99, 'profile']
        witnesses[0]['frame_reference'] = other_frame
        draws = [*self.draws, dict(finished_ns=self.origin + 31_000_000_000, displayed=True,
                                   reference=json.dumps(other_frame))]
        capture_rows = [*self.capture_rows, dict(received_ns=self.origin + 31_000_000_000,
                                                  frame_reference=other_frame)]
        checks, evidence = self.audit(witnesses=witnesses, draws=draws, capture_rows=capture_rows)
        self.assertTrue(checks['every_admitted_control_has_original_acquisition'])
        self.assertFalse(checks['every_window_control_joins_presented_capture'])
        self.assertTrue(any(row['frame_reference'] == other_frame for row in evidence['captured_frame_references']))

    def test_valid_control_frame_can_cross_a_window_boundary(self):
        origin = self.origin
        frame = ['epoch', 77, 'profile']
        goals = {side:[dict(sequence=1,source_original_ns=origin+30_001_000_000)] for side in ('left','right')}
        inputs = [dict(source_ns=str(origin+30_001_000_000))]
        witnesses = [dict(sequence=1,side=side,source_original_ns=origin+30_001_000_000,
            source_time_ns=origin+30_001_000_000,presented_ns=origin+29_999_500_000,
            frame_reference=frame) for side in ('left','right')]
        draws = [dict(finished_ns=origin+29_999_000_000,displayed=True,reference=json.dumps(frame)),
                 dict(finished_ns=origin+30_100_000_000,displayed=True,reference=json.dumps(['epoch',78,'profile']))]
        capture_rows = [dict(received_ns=origin+29_999_100_000,frame_reference=frame),
                        dict(received_ns=origin+30_100_100_000,frame_reference=['epoch',78,'profile'])]
        collision = [dict(owner_cycle_index=10,physics_revision=110,collision_sample_revision=109,
                          collision_sample_ns=origin+29_999_000_000)]
        checks,evidence = reader.window_evidence_joins(30,60,origin,inputs=inputs,goals=goals,
            witnesses=witnesses,draws=draws,capture_rows=capture_rows,cycle_indexes=[10],
            collision_bindings=collision,source_identity=self.source_identity,source_identity_ok=True,
            mapping_ok=True,witness_ok=True,media_ok=True,collision_ok=True)
        self.assertTrue(checks['every_admitted_control_has_original_acquisition'])
        self.assertTrue(checks['every_window_control_joins_presented_capture'])
        row=next(row for row in evidence['control_frame_bindings'] if row['side']=='left')
        self.assertEqual(row['draw_finished_ns'],[origin+29_999_000_000])
        self.assertEqual(row['capture_received_ns'],[origin+29_999_100_000])

    def test_missing_original_acquisition_breaks_control_join(self):
        inputs = [v for v in self.inputs if int(v['source_ns']) != self.goals['left'][0]['source_original_ns']]
        checks, _ = self.audit(inputs=inputs)
        self.assertTrue(checks['original_acquisition_present'])
        self.assertFalse(checks['every_admitted_control_has_original_acquisition'])

    def test_mismatched_or_reordered_control_witness_fails(self):
        witnesses = copy.deepcopy(self.witnesses)
        witnesses[0]['sequence'] += 1
        checks, _ = self.audit(witnesses=witnesses)
        self.assertFalse(checks['every_admitted_control_has_original_acquisition'])
        witnesses = copy.deepcopy(self.witnesses)
        witnesses[0], witnesses[1] = witnesses[1], witnesses[0]
        checks, _ = self.audit(witnesses=witnesses)
        self.assertFalse(checks['every_admitted_control_has_original_acquisition'])

    def test_reordered_acquisitions_and_presentation_records_fail(self):
        inputs = copy.deepcopy(self.inputs)
        inputs[1], inputs[2] = inputs[2], inputs[1]
        checks, _ = self.audit(inputs=inputs)
        self.assertFalse(checks['original_acquisition_present'])
        draws = copy.deepcopy(self.draws)
        draws[1], draws[2] = draws[2], draws[1]
        checks, _ = self.audit(draws=draws)
        self.assertFalse(checks['displayed_media_joins_original_capture'])

    def test_missing_capture_collision_or_source_identity_fails(self):
        draws = copy.deepcopy(self.draws)
        draws[0]['reference'] = json.dumps(['other-epoch', 1, 'profile'])
        checks, _ = self.audit(draws=draws)
        self.assertFalse(checks['displayed_media_joins_original_capture'])
        checks, _ = self.audit(collision_bindings=self.collision_bindings[:1])
        self.assertFalse(checks['every_supported_cycle_joins_collision_evidence'])
        checks, _ = self.audit(source_identity_ok=False)
        self.assertFalse(checks['exact_source_identity_bound'])


if __name__ == '__main__':
    unittest.main()
