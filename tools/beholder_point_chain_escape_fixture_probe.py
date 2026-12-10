"""Bounded, read-only overlap pass over the pre-positioned escape PIE fixture."""

from dataclasses import dataclass
import math

from beholder_point_chain_contact_sensor_probe import _transform_signature, _xyz
from beholder_point_chain_escape_fixture import build_escape_fixture_placements


@dataclass(frozen=True)
class EscapeSampleHit:
    fraction: float
    part: str
    expected_paths: tuple[str, ...]
    actual_paths: tuple[str, ...]
    matches_expected: bool


@dataclass(frozen=True)
class EscapeEyeControlHit:
    case: str
    actual_paths: tuple[str, ...]
    matches_expected: bool


def probe_escape_eye_control(expected_world, eye, target):
    """Positive control of the 3 cm stock sphere, followed by a clear query.

    The caller owns the two stationary actors. No result is classified as a
    section contact, and neither query certifies clearance of a moving eye.
    """
    import unreal

    ed = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)
    cc = unreal.CollisionChannel
    center = (9000, 8000, 8000)
    specs = ((eye, "Sphere", center, (.06,) * 3, cc.ECC_BEHOLDER_SECTION_SENSOR),
             (target, "Cube", (9002, 8000, 8000), (.02,) * 3, cc.ECC_WORLD_STATIC))

    def stamp():
        if expected_world is None or ed.get_game_world() != expected_world or eye == target:
            raise ValueError("Expected two distinct components in the current PIE world")
        result = []
        owners = []
        for comp, mesh_name, position, scale, channel in specs:
            if not isinstance(comp, unreal.StaticMeshComponent):
                raise ValueError("Expected stock static mesh fixture components")
            owner = comp.get_owner()
            if owner is None or owner.get_world() != expected_world or owner.get_editor_property("root_component") != comp:
                raise ValueError("Expected a fixture root mesh in the current PIE world")
            owners.append(owner)
            mesh = comp.get_editor_property("static_mesh")
            tr = _transform_signature(comp.get_world_transform())
            if (mesh is None or mesh.get_path_name() != f"/Engine/BasicShapes/{mesh_name}.{mesh_name}"
                    or tr != (position, (0, 0, 0, 1), scale)
                    or comp.get_collision_enabled() != unreal.CollisionEnabled.QUERY_ONLY
                    or comp.get_collision_object_type() != channel or comp.generate_overlap_events is not False
                    or comp.is_simulating_physics()
                    or comp.get_editor_property("body_instance").get_editor_property("auto_weld") is not False):
                raise ValueError(f"Unexpected eye control setup: {comp.get_path_name()}")
            lo, hi = comp.get_local_bounds()
            if math.dist(_xyz(lo), (-50,) * 3) > 1e-5 or math.dist(_xyz(hi), (50,) * 3) > 1e-5:
                raise ValueError("Expected centered 100 cm stock meshes")
            result.append((comp.get_path_name(), owner.get_path_name(), tr))
        if owners[0] == owners[1]:
            raise ValueError("Eye and cube must have different owners")
        return tuple(result)

    baseline = stamp()
    filters = [unreal.ObjectTypeQuery.OBJECT_TYPE_QUERY1, unreal.ObjectTypeQuery.OBJECT_TYPE_QUERY2]
    rows = []
    for case, position, expected in (("center", center, (target,)), ("offset", (8980, 8000, 8000), ())):
        if stamp() != baseline:
            raise RuntimeError("Eye fixture changed before query")
        tr = eye.get_world_transform()
        tr.translation = unreal.Vector(*position)
        raw = unreal.SystemLibrary.component_overlap_components(eye, tr, filters, None, [])
        if raw is None:
            hit, overlaps = False, ()
        elif isinstance(raw, unreal.Array):
            hit, overlaps = True, tuple(raw)
        elif (isinstance(raw, (tuple, list)) and len(raw) == 2 and type(raw[0]) is bool
              and isinstance(raw[1], (unreal.Array, tuple, list))):
            hit, overlaps = raw[0], tuple(raw[1])
        else:
            raise ValueError("Unexpected eye overlap result encoding")
        if hit != bool(overlaps) or any(not isinstance(c, unreal.PrimitiveComponent) for c in overlaps):
            raise ValueError("Inconsistent eye overlap result")
        if stamp() != baseline:
            raise RuntimeError("Eye fixture changed during query")
        matches = overlaps == expected
        rows.append(EscapeEyeControlHit(case, tuple(c.get_path_name() for c in overlaps), matches))
        if not matches:
            break
    return tuple(rows)


def probe_escape_sample_pass(expected_world, groups, *, sibling_enabled):
    """Run up to nine queries in one phase; the caller owns setup and phase changes.

    Each ordered group is (section_0, section_1, eye, primary, sibling),
    with exact live components from the caller's owned actor inventory.
    A mismatch is returned as the last row. Invalid state or encoding raises.
    This function never starts PIE, places shapes, enables collision or moves a leg.
    """
    import unreal

    if type(sibling_enabled) is not bool or type(groups) is not tuple or len(groups) != 3:
        raise ValueError("Expected three explicit fixture groups and an explicit phase")
    layouts = build_escape_fixture_placements()
    if any(type(group) is not tuple or len(group) != 5 for group in groups):
        raise ValueError("Expected precisely five registered shapes per group")
    ed = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)
    enabled = unreal.CollisionEnabled.QUERY_ONLY
    disabled = unreal.CollisionEnabled.NO_COLLISION
    cc = unreal.CollisionChannel
    filters = [unreal.ObjectTypeQuery.OBJECT_TYPE_QUERY1, unreal.ObjectTypeQuery.OBJECT_TYPE_QUERY2]
    tol = 1e-5

    def stamp():
        if expected_world is None or ed.get_game_world() != expected_world:
            raise ValueError("Expected the current PIE world")
        rows, paths, owner_paths = [], set(), set()
        for layout, group in zip(layouts, groups):
            specs = (*layout.sources, layout.primary, layout.sibling)
            owners = []
            for i, (component, spec) in enumerate(zip(group, specs)):
                if not isinstance(component, unreal.StaticMeshComponent):
                    raise ValueError("Expected explicit live static mesh components")
                owner = component.get_owner()
                path = component.get_path_name()
                if owner is None or owner.get_world() != expected_world or path in paths:
                    raise ValueError("Foreign, unowned or repeated fixture component")
                paths.add(path)
                owners.append(owner)
                transform = component.get_world_transform()
                sig = _transform_signature(transform)
                mode = disabled if i == 4 and not sibling_enabled else enabled
                channel = cc.ECC_BEHOLDER_SECTION_SENSOR if i < 3 else cc.ECC_WORLD_STATIC
                mesh = component.get_editor_property("static_mesh")
                if (mesh is None or mesh.get_path_name() != f"/Engine/BasicShapes/{spec.mesh}.{spec.mesh}"
                        or component.get_collision_enabled() != mode or component.get_collision_object_type() != channel
                        or component.generate_overlap_events is not False or component.is_simulating_physics()
                        or component.get_editor_property("body_instance").get_editor_property("auto_weld") is not False
                        or math.dist(sig[0], spec.center_cm) > tol or math.dist(sig[2], spec.scale) > tol):
                    raise ValueError(f"Unexpected fixture setup: {path}")
                lo, hi = component.get_local_bounds()
                if math.dist(_xyz(lo), (-50, -50, -50)) > tol or math.dist(_xyz(hi), (50, 50, 50)) > tol:
                    raise ValueError(f"Unexpected stock mesh bounds: {path}")
                if spec.axial_direction is not None:
                    expected_end = tuple(v + 50 * spec.scale[2] * d
                                         for v, d in zip(spec.center_cm, spec.axial_direction))
                    actual_end = _xyz(transform.transform_location(unreal.Vector(0, 0, 50)))
                    if math.dist(actual_end, expected_end) > tol:
                        raise ValueError(f"Incorrect cylinder axis: {path}")
                elif min(math.dist(sig[1], (0, 0, 0, w)) for w in (1, -1)) > tol:
                    raise ValueError(f"Expected unrotated sphere or box: {path}")
                rows.append((path, owner.get_path_name(), sig, mode, channel))
            group_owners = {x.get_path_name() for x in owners[:4]}
            if owners[3] != owners[4] or len(group_owners) != 4 or owner_paths & group_owners:
                raise ValueError("Sources must have distinct owners; blocks must share their owner")
            owner_paths.update(group_owners)
        return tuple(rows)

    baseline = stamp()
    results = []
    for layout, group in zip(layouts, groups):
        targets = {"primary": group[3], "sibling": group[4]}
        expected = layout.sample.with_sibling if sibling_enabled else layout.sample.primary_only
        for spec, source, hits in zip(layout.sources, group[:3], expected):
            if stamp() != baseline:
                raise RuntimeError("Fixture changed before query")
            raw = unreal.SystemLibrary.component_overlap_components(source, source.get_world_transform(), filters, None, [])
            if raw is None:
                hit, overlaps = False, ()
            elif isinstance(raw, unreal.Array):
                hit, overlaps = True, tuple(raw)
            elif (isinstance(raw, (tuple, list)) and len(raw) == 2 and type(raw[0]) is bool
                  and isinstance(raw[1], (unreal.Array, tuple, list))):
                hit, overlaps = raw[0], tuple(raw[1])
            else:
                raise ValueError("Unexpected overlap result encoding")
            if hit != bool(overlaps) or any(not isinstance(c, unreal.PrimitiveComponent) for c in overlaps):
                raise ValueError("Inconsistent overlap result")
            if stamp() != baseline:
                raise RuntimeError("Fixture changed during query")
            wanted = tuple(targets[role] for role in hits)
            matches = len(overlaps) == len(wanted) and all(c in overlaps for c in wanted)
            results.append(EscapeSampleHit(layout.sample.fraction, spec.role,
                                          tuple(c.get_path_name() for c in wanted),
                                          tuple(c.get_path_name() for c in overlaps), matches))
            if not matches:
                return tuple(results)
    return tuple(results)
