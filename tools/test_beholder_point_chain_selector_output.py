"""Standalone selector decoding cases using fake Unreal binding types."""

from enum import Enum
from types import SimpleNamespace
import unittest

from beholder_point_chain_unreal_track import (
    _directed_preflight_output_values, _selector_output_values, _step_output_values,
)


class Vector:
    def __init__(self, x, y, z):
        self.x, self.y, self.z = x, y, z


class Array(list):
    pass


class ObjectTypeQuery(Enum):
    STATIC = 0
    DYNAMIC = 1


class SelectorOutputTests(unittest.TestCase):
    def setUp(self):
        self.unreal = SimpleNamespace(Array=Array, Vector=Vector, ObjectTypeQuery=ObjectTypeQuery)
        self.primary = [Vector(0, 0, 0), Vector(750, 0, 0)]
        self.alternate = [Vector(0, 0, 0), Vector(700, 10, 0)]
        self.types = (ObjectTypeQuery.STATIC, ObjectTypeQuery.DYNAMIC)
        self.status = (0, 0, -1, -1, -1)
        self.echoes = (
            Array(Vector(v.x, v.y, v.z) for v in self.primary),
            Array(Vector(v.x, v.y, v.z) for v in self.alternate),
            Array(self.types),
        )

    def decode(self, raw):
        return _selector_output_values(self.unreal, raw, self.primary, self.alternate, self.types)

    def test_accepts_observed_shape_with_exact_array_echoes(self):
        self.assertEqual(self.decode(self.echoes + self.status), self.status)

    def test_accepts_five_integer_outputs_without_echoes(self):
        self.assertEqual(self.decode(self.status), self.status)

    def test_refuses_swapped_or_changed_track_echoes(self):
        a, b, types = self.echoes
        for echoes in ((b, a, types), (Array([*a[:-1], Vector(749, 0, 0)]), b, types)):
            with self.subTest(echoes=echoes), self.assertRaisesRegex(RuntimeError, "array echoes"):
                self.decode(echoes + self.status)

    def test_refuses_wrong_filter_type_or_order(self):
        for values in ((1, 0), tuple(reversed(self.types))):
            with self.subTest(values=values), self.assertRaisesRegex(RuntimeError, "array echoes"):
                self.decode(self.echoes[:2] + (Array(values),) + self.status)

    def test_refuses_wrong_arity_or_boolean_status(self):
        for raw in (self.status[:-1], self.echoes + (False,) + self.status[1:]):
            with self.subTest(raw=raw), self.assertRaisesRegex(RuntimeError, "expected five integers"):
                self.decode(raw)

    def test_step_accepts_plain_and_echoed_status_pairs(self):
        for status in ((True, 1), (False, 0)):
            for raw in (status, (self.echoes[0], self.echoes[2], *status)):
                with self.subTest(raw=raw):
                    self.assertEqual(_step_output_values(self.unreal, raw, self.primary, self.types), status)

    def test_step_rejects_changed_track_and_filter_echoes(self):
        a, b, types = self.echoes
        for raw in ((b, types, True, 1), (a, Array(reversed(self.types)), False, 0)):
            with self.subTest(raw=raw), self.assertRaisesRegex(RuntimeError, "array echoes"):
                _step_output_values(self.unreal, raw, self.primary, self.types)

    def test_step_keeps_status_types_strict(self):
        for raw in ((1, 1), (False, True), (True,)):
            with self.subTest(raw=raw), self.assertRaisesRegex(RuntimeError, "Unexpected Blueprint step output"):
                _step_output_values(self.unreal, raw, self.primary, self.types)

    def test_directed_preflight_accepts_plain_and_echoed_status(self):
        for status in ((True, 0, -1), (False, 6, 1)):
            for raw in (status, (self.echoes[0], self.echoes[2], *status)):
                with self.subTest(raw=raw):
                    actual = _directed_preflight_output_values(self.unreal, raw, self.primary, self.types)
                    self.assertEqual(actual, status)

    def test_directed_preflight_rejects_inconsistent_echoes(self):
        a, b, types = self.echoes
        for raw in ((b, types, True, 0, -1), (a, Array(reversed(self.types)), True, 0, -1)):
            with self.subTest(raw=raw), self.assertRaisesRegex(RuntimeError, "array echoes"):
                _directed_preflight_output_values(self.unreal, raw, self.primary, self.types)

    def test_directed_preflight_keeps_status_types_strict(self):
        for raw in ((1, 0, -1), (False, False, 0), (False, 6, True)):
            with self.subTest(raw=raw), self.assertRaisesRegex(RuntimeError, "Unexpected Blueprint directed"):
                _directed_preflight_output_values(self.unreal, raw, self.primary, self.types)
