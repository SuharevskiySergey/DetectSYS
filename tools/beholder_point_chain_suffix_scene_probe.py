"""Bounded, observational scene checks for the suffix-pivot sweep plan."""

from dataclasses import dataclass
import math

from beholder_point_chain import _number, _vector
from beholder_point_chain_contact_sensor_probe import _transform_signature
from beholder_point_chain_suffix_pivot import SuffixSweepCell
from beholder_point_chain_unreal_track import prototype_obstacle_object_types


@dataclass(frozen=True)
class SuffixSceneProbe:
    status: str
    calls: int
    hits: tuple  # (part, angle interval, exact component paths)
    reason: str = ""


def inspect_suffix_sweep_cells(cells, *, point_count, pivot_index, angle_deg, subdivisions,
                               max_queries, source_path, world_origin, read_scene_stamp, query,
                               include_fixed_prefix=False, clear_control=False):
    """Run a complete grid or stop on the first refusal; never authorize motion.

    The caller must supply the generated model bounds and authenticate the
    source, frame and live fixture. An overlap of the exact source pair is
    recorded, not exempted. All other hits, including same-actor siblings,
    are conservative blockers. The positive start control is mandatory in
    contact mode. A separate no-contact control requires every cell empty;
    it cannot be used to reinterpret the original contact fixture.
    """
    angle = _number(angle_deg, "pivot angle")
    origin = _vector(world_origin, "world origin")
    if (type(point_count) is not int or not 4 <= point_count <= 256
            or type(pivot_index) is not int or not 1 <= pivot_index <= point_count - 3
            or type(subdivisions) is not int or not 1 <= subdivisions <= 16
            or not 0 < angle <= 90 or type(max_queries) is not int or not 1 <= max_queries <= 256
            or not isinstance(source_path, str) or not source_path or source_path != source_path.strip()
            or not callable(read_scene_stamp) or not callable(query) or type(include_fixed_prefix) is not bool
            or type(clear_control) is not bool or (clear_control and not include_fixed_prefix)):
        raise ValueError("Expected a bounded model grid and explicit fixture callbacks")
    first_part = 0 if include_fixed_prefix else pivot_index
    count = subdivisions * (point_count - first_part)
    if type(cells) is not tuple or len(cells) != count or count > max_queries:
        raise ValueError("Incomplete sweep grid or insufficient query budget")
    parts = (*range(first_part, point_count - 1), "head")
    source_part = pivot_index + 1
    expected = tuple((p, (angle * (j / subdivisions), angle * ((j + 1) / subdivisions)))
                     for j in range(subdivisions) for p in parts)
    samples = []
    for cell, key in zip(cells, expected):
        if type(cell) is not SuffixSweepCell or (cell.part, cell.angle_interval_deg) != key:
            raise ValueError("Sweep cells do not cover the complete ordered grid")
        lo, hi = _vector(cell.minimum, "local bound minimum"), _vector(cell.maximum, "local bound maximum")
        if any(a >= b for a, b in zip(lo, hi)):
            raise ValueError("Degenerate local cell bounds")
        lo = tuple(math.nextafter(a + b, -math.inf) for a, b in zip(lo, origin))
        hi = tuple(math.nextafter(a + b, math.inf) for a, b in zip(hi, origin))
        center = tuple(a * .5 + b * .5 for a, b in zip(lo, hi))
        extent = tuple(math.nextafter(max(c - a, b - c), math.inf) for a, b, c in zip(lo, hi, center))
        if not all(map(math.isfinite, lo + hi + center)) or not all(math.isfinite(x) and x > 0 for x in extent):
            raise ValueError("Unrepresentable world bounds")
        samples.append((cell, center, extent))

    hits, calls = [], 0
    try:
        baseline = read_scene_stamp()
        if type(baseline) is not str or not baseline:
            raise ValueError("Expected an immutable fixture stamp")
        for cell, center, extent in samples:
            if read_scene_stamp() != baseline:
                raise ValueError("Fixture changed before query")
            calls += 1
            paths = query(center, extent)
            if read_scene_stamp() != baseline:
                raise ValueError("Fixture changed during query")
            if (type(paths) is not tuple or any(type(p) is not str or not p or p != p.strip() for p in paths)
                    or len(set(paths)) != len(paths)):
                raise ValueError("Unexpected component paths")
            if paths:
                hits.append((cell.part, cell.angle_interval_deg, paths))
            if (clear_control and paths) or any(p != source_path or cell.part != source_part for p in paths):
                return SuffixSceneProbe("PREDICTED_BLOCK", calls, tuple(hits), "Unexpected component/part pair")
            if (not clear_control and cell.part == source_part and cell.angle_interval_deg[0] == 0
                    and paths != (source_path,)):
                raise ValueError("Missing source component in the initial interval")
    except (AttributeError, OverflowError, RuntimeError, TypeError, ValueError) as error:
        return SuffixSceneProbe("UNKNOWN", calls, tuple(hits), str(error))
    return SuffixSceneProbe("CLEAR_CONTROL_MATCHED" if clear_control else "SOURCE_PAIR_UNRESOLVED", calls, tuple(hits))


def probe_unreal_suffix_sweep(expected_world, leg, source_component, cells, *, read_fixture_stamp,
                             point_count, pivot_index, angle_deg, subdivisions, max_queries, world_origin,
                             include_fixed_prefix=False, clear_control=False):
    """Use WorldStatic/WorldDynamic box overlaps with no ignore list.

    Caller must admit the exact disposable instances and verify head and
    section geometry used to build the plan; the stamp is not a scene lock.
    """
    import unreal

    origin = _vector(world_origin, "world origin")
    editor = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)
    root = leg.get_editor_property("LegRoot")
    source_path = source_component.get_path_name()
    owner = source_component.get_owner()
    filters = list(prototype_obstacle_object_types())
    if not callable(read_fixture_stamp):
        raise ValueError("Expected a read-only fixture stamp callback")

    def stamp():
        if (expected_world is None or editor.get_game_world() != expected_world or leg.get_world() != expected_world
                or not isinstance(source_component, unreal.PrimitiveComponent) or owner is None or owner == leg
                or source_component.get_owner() != owner or owner.get_world() != expected_world
                or source_component.get_path_name() != source_path or source_component.is_simulating_physics()
                or source_component.get_collision_object_type() not in (unreal.CollisionChannel.ECC_WORLD_STATIC,
                                                                         unreal.CollisionChannel.ECC_WORLD_DYNAMIC)
                or source_component.get_collision_enabled() not in (unreal.CollisionEnabled.QUERY_ONLY,
                                                                      unreal.CollisionEnabled.QUERY_AND_PHYSICS)
                or root != leg.get_editor_property("LegRoot") or root.get_owner() != leg
                or _transform_signature(root.get_world_transform()) != (origin, (0, 0, 0, 1), (1, 1, 1))):
            raise ValueError("Unadmitted source component or world-aligned fixture")
        observed = read_fixture_stamp()
        if type(observed) is not str or not observed:
            raise ValueError("Missing independent fixture stamp")
        return repr((observed, _transform_signature(source_component.get_world_transform()),
                     source_component.get_collision_enabled(), source_component.get_collision_object_type()))

    def query(center, extent):
        raw = unreal.SystemLibrary.box_overlap_components(leg, unreal.Vector(*center), unreal.Vector(*extent),
                                                          filters, None, [])
        if raw is None:
            components = ()
        elif isinstance(raw, unreal.Array) and len(raw):
            components = raw
        elif (isinstance(raw, (tuple, list)) and len(raw) == 2 and type(raw[0]) is bool
              and isinstance(raw[1], (unreal.Array, tuple, list)) and raw[0] == bool(len(raw[1]))):
            components = raw[1]
        else:
            raise ValueError("Unexpected box overlap result")
        if any(not isinstance(c, unreal.PrimitiveComponent) or c.get_owner() is None
               or c.get_owner().get_world() != expected_world for c in components):
            raise ValueError("Unexpected overlap component or world")
        if any(c.get_path_name() == source_path and c != source_component for c in components):
            raise ValueError("Source component identity changed")
        return tuple(c.get_path_name() for c in components)

    return inspect_suffix_sweep_cells(
        cells, point_count=point_count, pivot_index=pivot_index, angle_deg=angle_deg,
        subdivisions=subdivisions, max_queries=max_queries, source_path=source_path,
        world_origin=origin, read_scene_stamp=stamp, query=query, include_fixed_prefix=include_fixed_prefix,
        clear_control=clear_control,
    )
