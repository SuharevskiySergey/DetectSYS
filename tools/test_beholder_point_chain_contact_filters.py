"""Synthetic admission cases; these do not inspect the engine's channel table."""

import unittest

from beholder_point_chain_contact_filters import admit_section_contact_filters


class SectionContactFilterTests(unittest.TestCase):
    base = ("WorldStatic", "WorldDynamic")
    sensor = "BeholderSectionSensor"

    def admit(self, movement, targets, sensor=None):
        return admit_section_contact_filters(
            sensor_type=self.sensor if sensor is None else sensor,
            movement_types=movement,
            contact_target_types=targets,
        )

    def test_keeps_extra_blockers_and_contact_only_targets(self):
        movement = self.base + ("PhysicsBody",)
        targets = movement + ("Pawn",)
        result = self.admit(movement, targets)
        self.assertEqual((result.movement_types, result.contact_target_types), (movement, targets))

    def test_rejects_stock_sensor_type(self):
        with self.assertRaises(ValueError):
            self.admit(self.base, self.base, sensor="physicsbody")

    def test_rejects_sensor_in_either_filter_case_insensitively(self):
        extended = self.base + (self.sensor.lower(),)
        for movement, targets in ((extended, extended), (self.base, extended)):
            with self.subTest(movement=movement), self.assertRaises(ValueError):
                self.admit(movement, targets)

    def test_rejects_missing_baseline_or_missing_contact_coverage(self):
        for movement, targets in ((self.base[:1], self.base), (self.base + ("PhysicsBody",), self.base)):
            with self.subTest(movement=movement), self.assertRaises(ValueError):
                self.admit(movement, targets)

    def test_rejects_duplicate_or_malformed_input(self):
        for targets in (self.base + ("worldstatic",), self.base + ("",), "WorldStatic"):
            with self.subTest(targets=targets), self.assertRaises(ValueError):
                self.admit(self.base, targets)
