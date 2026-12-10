"""Synthetic API tests; no Unreal process or collision scene is used."""

from dataclasses import replace
import sys
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from beholder_point_chain_escape_candidate import review_two_section_escape
from beholder_point_chain_escape_fixture import DIAMETERS_CM, EYE_RADIUS_CM, LIFT_CM, POINTS, PRIMARY
from beholder_point_chain_escape_scene_probe import probe_escape_scene_bounds


class Primitive:
    def __init__(self, owner, name):
        self.owner, self.name = owner, name

    def get_owner(self):
        return self.owner

    def get_path_name(self):
        return self.name

    def get_collision_object_type(self):
        return "static"

    def get_collision_enabled(self):
        return "query only"

    def is_simulating_physics(self):
        return False


class EscapeSceneProbeTests(unittest.TestCase):
    def setUp(self):
        self.world = object()
        self.owner = SimpleNamespace(get_world=lambda: self.world)
        self.primary = Primitive(self.owner, "Block.Primary")
        self.sibling = Primitive(self.owner, "Block.Sibling")
        self.query = Mock()
        self.stamp = Mock(return_value="fixture unchanged")
        engine = ModuleType("unreal")
        engine.UnrealEditorSubsystem = object()
        engine.get_editor_subsystem = lambda _: SimpleNamespace(get_game_world=lambda: self.world)
        engine.Vector = lambda *xyz: xyz
        engine.PrimitiveComponent = Primitive
        engine.Array = type("Array", (list,), {})
        engine.CollisionChannel = SimpleNamespace(ECC_WORLD_STATIC="static")
        engine.CollisionEnabled = SimpleNamespace(QUERY_ONLY="query only")
        engine.ObjectTypeQuery = SimpleNamespace(OBJECT_TYPE_QUERY1="static", OBJECT_TYPE_QUERY2="dynamic")
        engine.SystemLibrary = SimpleNamespace(box_overlap_components=self.query)
        self.engine = engine
        self.plan = review_two_section_escape(
            points=POINTS, lift_cm=LIFT_CM, diameters_cm=DIAMETERS_CM, eye_radius_cm=EYE_RADIUS_CM,
            max_length_cm=40, max_bend_degrees=90, margin_cm=.01, contact_box=PRIMARY, other_boxes=(),
        )

    def probe(self, *, budget=3, plan=None):
        with patch.dict(sys.modules, unreal=self.engine):
            return probe_escape_scene_bounds(
                self.world, self.owner, self.plan if plan is None else plan, world_origin=(8000, 8000, 8000),
                source_component=self.primary, read_scene_stamp=self.stamp, max_queries=budget,
            )

    def test_source_pair_stays_unresolved_and_no_actor_is_ignored(self):
        self.query.side_effect = [self.engine.Array([self.primary]), None, (False, [])]
        result = self.probe()
        self.assertEqual((result.status, result.calls), ("SOURCE_PAIR_UNRESOLVED", 3))
        self.assertEqual(result.hits[0].component_paths, ("Block.Primary",))
        for call, cell in zip(self.query.call_args_list, self.plan.sweep_cells):
            ctx, center, extent, filters, component_filter, ignored = call.args
            self.assertIs(ctx, self.owner)
            self.assertEqual((filters, component_filter, ignored), (["static", "dynamic"], None, []))
            for c, r, lo, hi in zip(center, extent, cell.minimum, cell.maximum):
                self.assertLessEqual(c - r, 8000 + lo)
                self.assertGreaterEqual(c + r, 8000 + hi)

    def test_sibling_of_contact_owner_stops_at_first_box(self):
        self.query.return_value = (True, [self.primary, self.sibling])
        result = self.probe()
        self.assertEqual((result.status, result.calls), ("PREDICTED_BLOCK", 1))
        self.assertEqual(result.hits[0].component_paths, ("Block.Primary", "Block.Sibling"))
        self.query.assert_called_once()

    def test_source_component_at_other_part_blocks(self):
        self.query.side_effect = [(True, [self.primary]), (True, [self.primary])]
        result = self.probe()
        self.assertEqual((result.status, result.calls, result.hits[-1].part), ("PREDICTED_BLOCK", 2, 1))

    def test_scene_change_during_query_discards_that_hit(self):
        self.stamp.side_effect = ["before", "before", "after"]
        self.query.return_value = (True, [self.primary])
        result = self.probe()
        self.assertEqual((result.status, result.calls, result.hits), ("UNKNOWN", 1, ()))
        self.assertIn("Scene changed", result.reason)
        self.query.assert_called_once()

    def test_budget_and_reordered_plan_reject_before_queries(self):
        with self.assertRaisesRegex(ValueError, "budget"):
            self.probe(budget=2)
        with self.assertRaisesRegex(ValueError, "ordered model grid"):
            self.probe(plan=replace(self.plan, sweep_cells=self.plan.sweep_cells[::-1]))
        self.query.assert_not_called()

    def test_empty_or_malformed_results_do_not_certify_clearance(self):
        self.query.return_value = None
        result = self.probe()
        self.assertEqual((result.status, result.calls), ("UNKNOWN", 3))
        self.assertIn("source pair", result.reason)
        self.query.reset_mock(return_value=True)
        self.query.return_value = (False, [self.primary])
        result = self.probe()
        self.assertEqual((result.status, result.calls), ("UNKNOWN", 1))
