"""Read-only Unreal overlap diagnostic for a stationary withdrawal fixture."""

from dataclasses import dataclass
import math

from beholder_point_chain import _vector
from beholder_point_chain_escape_candidate import EscapeCandidateReview, EscapeSweepCell


@dataclass(frozen=True)
class EscapeSceneCellHit:
    part: int | str
    time_interval: tuple[float, float]
    component_paths: tuple[str, ...]


@dataclass(frozen=True)
class EscapeSceneProbe:
    status: str
    calls: int
    hits: tuple[EscapeSceneCellHit, ...]
    reason: str = ""


def probe_escape_scene_bounds(expected_world, world_context, plan, *, world_origin,
                              source_component, read_scene_stamp, max_queries):
    """Query the full exported AABB plan without applying poses or ignoring actors.

    The model frame must be world-aligned; only a translation is supported.
    The caller must admit the exact fixture objects and supply a read-only
    stamp of its configuration. Stamp equality is not proof of a scene lock.
    An initial source hit on section 0 remains unresolved; this diagnostic
    cannot approve its exception or return CLEAR. Run positive controls
    separately before interpreting empty queries.
    """
    import unreal

    if (type(plan) is not EscapeCandidateReview or plan.verdict != "MODEL_ONLY"
            or type(plan.sweep_cells) is not tuple or not callable(read_scene_stamp)
            or type(max_queries) is not int or not 1 <= max_queries <= 513):
        raise ValueError("Expected a complete model plan, scene reader and explicit query budget")
    cells = plan.sweep_cells
    n = math.isqrt(max(0, (len(cells) - 1) // 2))
    if not 1 <= n <= 16 or len(cells) != 2 * n * n + 1 or len(cells) > max_queries:
        raise ValueError("Invalid cell count or insufficient query budget")
    intervals = [(i / n, (i + 1) / n) for i in range(n)]
    expected = [(p, t, u) for p in (0, 1) for t in intervals for u in intervals]
    expected.append(("eye", (0.0, 1.0), None))
    origin = _vector(world_origin, "world origin")
    queries = []
    for cell, key in zip(cells, expected):
        if type(cell) is not EscapeSweepCell or (cell.part, cell.time_interval, cell.axis_interval) != key:
            raise ValueError("Sweep cells do not cover the complete ordered model grid")
        local_lo, local_hi = _vector(cell.minimum, "cell minimum"), _vector(cell.maximum, "cell maximum")
        lo = tuple(math.nextafter(a + b, -math.inf) for a, b in zip(local_lo, origin))
        hi = tuple(math.nextafter(a + b, math.inf) for a, b in zip(local_hi, origin))
        if any(a >= b for a, b in zip(local_lo, local_hi)) or not all(map(math.isfinite, lo + hi)):
            raise ValueError("Invalid translated cell bounds")
        center = tuple(a * .5 + b * .5 for a, b in zip(lo, hi))
        extent = tuple(math.nextafter(max(c - a, b - c), math.inf) for a, b, c in zip(lo, hi, center))
        if not all(math.isfinite(e) and e > 0 for e in extent):
            raise ValueError("Invalid query extent")
        queries.append((cell, unreal.Vector(*center), unreal.Vector(*extent)))

    ed = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)

    def check_world():
        if (expected_world is None or ed.get_game_world() != expected_world
                or world_context.get_world() != expected_world
                or not isinstance(source_component, unreal.PrimitiveComponent)
                or source_component.get_owner() is None or source_component.get_owner().get_world() != expected_world
                or source_component.get_collision_object_type() != unreal.CollisionChannel.ECC_WORLD_STATIC
                or source_component.get_collision_enabled() != unreal.CollisionEnabled.QUERY_ONLY
                or source_component.is_simulating_physics()):
            raise ValueError("The contact fixture or PIE context is not admitted")

    hits, calls, saw_source = [], 0, False
    try:
        check_world()
        baseline = read_scene_stamp()
        if type(baseline) is not str or not baseline:
            raise ValueError("Expected an explicit immutable fixture stamp")
        filters = [unreal.ObjectTypeQuery.OBJECT_TYPE_QUERY1, unreal.ObjectTypeQuery.OBJECT_TYPE_QUERY2]
        for cell, center, extent in queries:
            check_world()
            if read_scene_stamp() != baseline:
                raise ValueError("Scene changed before query")
            calls += 1
            raw = unreal.SystemLibrary.box_overlap_components(world_context, center, extent, filters, None, [])
            if raw is None:
                overlaps = ()
            elif isinstance(raw, unreal.Array) and len(raw):
                overlaps = tuple(raw)
            elif (isinstance(raw, (tuple, list)) and len(raw) == 2 and type(raw[0]) is bool
                  and isinstance(raw[1], (unreal.Array, tuple, list)) and raw[0] == bool(raw[1])):
                overlaps = tuple(raw[1])
            else:
                raise ValueError("Unexpected box overlap result encoding")
            if any(not isinstance(c, unreal.PrimitiveComponent) or c.get_owner() is None
                   or c.get_owner().get_world() != expected_world for c in overlaps):
                raise ValueError("Unexpected overlap component or world")
            check_world()
            if read_scene_stamp() != baseline:
                raise ValueError("Scene changed during query")
            if overlaps:
                hits.append(EscapeSceneCellHit(cell.part, cell.time_interval, tuple(c.get_path_name() for c in overlaps)))
            if any(c != source_component or cell.part != 0 for c in overlaps):
                return EscapeSceneProbe("PREDICTED_BLOCK", calls, tuple(hits), "Unadmitted component/part pair")
            saw_source |= bool(overlaps)
    except (AttributeError, OverflowError, RuntimeError, TypeError, ValueError) as error:
        return EscapeSceneProbe("UNKNOWN", calls, tuple(hits), str(error))
    if not saw_source:
        return EscapeSceneProbe("UNKNOWN", calls, tuple(hits), "The expected source pair was not observed")
    return EscapeSceneProbe("SOURCE_PAIR_UNRESOLVED", calls, tuple(hits))
