from dataclasses import replace
import unittest

from beholder_point_chain_head_bounds_gate import HeadBoundsObservation
from beholder_point_chain_unreal_head_bounds import FrozenHeadReadback, admit_stock_head_sweep


class StockHeadSweepAdmissionTests(unittest.TestCase):
    def setUp(self):
        observation = HeadBoundsObservation(
            'PIE.Head', 1.0, (0, 0, 0), {'PIE.Head.Mesh': ((-2, -1, -1), (3, 1, 1))},
            {bone: ((10, 0, 0), (0, 0, 0, 1), (1, 1, 1)) for bone in ('Circle_003', 'Circle_004', 'Circle_005')},
        )
        self.captures = tuple(FrozenHeadReadback(replace(observation, game_time_s=t), ('fixed',)) for t in (1, 1.5, 2))
        self.current = replace(self.captures[-1], observation=replace(observation, game_time_s=2.1))

    def admit(self):
        return admit_stock_head_sweep(
            lambda: self.current, self.captures, min_span_s=.5,
            bounds_tolerance_cm=.01, bone_position_tolerance_cm=.01,
            bone_rotation_tolerance_deg=.01, bone_scale_tolerance=.00001,
        )

    def test_guard_rechecks_the_head_without_freezing_time(self):
        admission = self.admit()
        self.assertEqual(admission.envelope.maximum, (3, 1, 1))
        stamp = admission.read_guard_stamp()
        self.current = replace(self.current, observation=replace(self.current.observation, game_time_s=3))
        self.assertEqual(stamp, admission.read_guard_stamp())
        self.current = replace(self.current, fixture_frame=('moved',))
        with self.assertRaisesRegex(ValueError, 'no longer matches'):
            admission.read_guard_stamp()

    def test_guard_refuses_drift_even_within_initial_repeatability_tolerance(self):
        admission = self.admit()
        self.current.observation.component_bounds['PIE.Head.Mesh'] = ((-2, -1, -1), (3.001, 1, 1))
        with self.assertRaisesRegex(ValueError, 'no longer matches'):
            admission.read_guard_stamp()

    def test_admission_refuses_a_different_fixture_frame(self):
        self.captures = (replace(self.captures[0], fixture_frame=('different',)), *self.captures[1:])
        with self.assertRaisesRegex(ValueError, 'frame changed'):
            self.admit()
