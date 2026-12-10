from dataclasses import replace
import unittest

from beholder_point_chain_head_bounds_gate import HeadBoundsObservation, admit_repeated_head_bounds


class HeadBoundsGateTests(unittest.TestCase):
    def setUp(self):
        self.baseline = HeadBoundsObservation(
            'PIE.Head', 1, (0, 0, 0), {'PIE.Head.Mesh': ((-2, -1, -1), (3, 1, 1))},
            {'Claw': ((10, 0, 0), (0, 0, 0, 1), (1, 1, 1))},
        )

    def admit(self, *samples):
        return admit_repeated_head_bounds(
            samples, fixture_path='PIE.Head', component_paths=('PIE.Head.Mesh',), bone_names=('Claw',),
            min_span_s=.5, bounds_tolerance_cm=.01, bone_position_tolerance_cm=.01,
            bone_rotation_tolerance_deg=.01, bone_scale_tolerance=.00001,
        )

    def test_unions_bounds_and_accepts_equivalent_quaternion_sign(self):
        end = replace(self.baseline, game_time_s=2,
                      component_bounds={'PIE.Head.Mesh': ((-2.005, -1, -1), (3.005, 1, 1))},
                      evaluated_bones={'Claw': ((10, 0, 0), (0, 0, 0, -1), (1, 1, 1))})
        envelope = self.admit(self.baseline, replace(self.baseline, game_time_s=1.5), end)
        self.assertEqual((envelope.minimum, envelope.maximum), ((-2.005, -1, -1), (3.005, 1, 1)))

    def test_same_commands_do_not_hide_bone_motion(self):
        changed = replace(self.baseline, game_time_s=2,
                          evaluated_bones={'Claw': ((12, 0, 0), (0, 0, 0, 1), (1, 1, 1))})
        with self.assertRaisesRegex(ValueError, 'bone pose changed'):
            self.admit(self.baseline, replace(self.baseline, game_time_s=1.5), changed)

    def test_pairwise_check_refuses_drift_even_if_first_sample_is_between_later_ones(self):
        def sample(t, upper):
            return replace(self.baseline, game_time_s=t, component_bounds={'PIE.Head.Mesh': ((-2, -1, -1), (upper, 1, 1))})
        with self.assertRaisesRegex(ValueError, 'Component bounds changed'):
            self.admit(self.baseline, sample(1.5, 2.992), sample(2, 3.008))

    def test_refuses_stale_time_and_incomplete_inventory(self):
        middle = replace(self.baseline, game_time_s=1.25)
        cases = ((replace(self.baseline, game_time_s=1.25), 'strictly increasing'),
                 (replace(self.baseline, game_time_s=1.4), 'Insufficient game-time span'),
                 (replace(self.baseline, game_time_s=2, evaluated_bones={}), 'inventory changed'))
        for end, reason in cases:
            with self.subTest(reason=reason), self.assertRaisesRegex(ValueError, reason):
                self.admit(self.baseline, middle, end)
