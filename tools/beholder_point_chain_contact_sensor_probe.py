"""Explicit controls for a disposable section contact sensor."""

from dataclasses import dataclass
import math

from beholder_point_chain_contact_policy import ContactEvidence, ConfirmedContact, summarize_contact_evidence
from beholder_point_chain_unreal_clearance import _xyz


@dataclass(frozen=True)
class ContactSensorControl:
    case: str
    reported_overlap: bool
    component_paths: tuple[str, ...]
    matches_expected: bool
    evidence: str


def _fixture_contact_evidence(overlaps, external_target, own_target=None):
    """Classify only the exact admitted targets, never infer from a case name."""
    contacts = []
    complete = True
    for component in overlaps:
        if component == external_target:
            contacts.append(ConfirmedContact.EXTERNAL_SECTION)
        elif own_target is not None and component == own_target:
            contacts.append(ConfirmedContact.OWN_ASSEMBLY)
        else:
            complete = False
    return summarize_contact_evidence(contacts, complete=complete, predicted_block=False)


def _transform_signature(transform):
    q = transform.rotation
    signature = _xyz(transform.translation), (q.x, q.y, q.z, q.w), _xyz(transform.scale3d)
    if not all(math.isfinite(v) for group in signature for v in group):
        raise ValueError("Nonfinite sensor transform")
    return signature


def probe_external_contact_sensor_controls(expected_world, source, external_target, *,
                                           clear_transform, external_transform, object_types):
    """Run the clear and external-overlap controls only; own assembly is not checked."""
    return _probe_controls(expected_world, (source, external_target), (
        ("clear", clear_transform, ()),
        ("external", external_transform, (external_target,)),
    ), object_types)


def probe_contact_sensor_length_controls(expected_world, source, external_target, *,
                                         centered_transform, offset_transform,
                                         expect_offset_overlap, object_types):
    """Check one registered length, with a positive control at the cube center.

    Repeat explicitly after changing only the disposable source's axial scale.
    The two query positions must remain fixed between lengths. This helper does
    not resize or move either component; each query uses the live source scale.
    """
    if type(expect_offset_overlap) is not bool:
        raise ValueError("Specify the expected offset overlap as a boolean")
    return _probe_controls(expected_world, (source, external_target), (
        ("centered", centered_transform, (external_target,)),
        ("axial_offset", offset_transform, (external_target,) if expect_offset_overlap else ()),
    ), object_types, stop_on_mismatch=True)


def require_pie_fixture_actor(expected_world, *, actor_path, class_path, tag):
    """Read-only admission by exact spawn-receipt path, preflight class path and unique tag.

    Use the class path verified before PIE; do not load editor assets here.
    Actor admission alone does not verify the fixture's components or collision.
    """
    import unreal

    editor = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)
    if expected_world is None or editor.get_game_world() != expected_world:
        raise ValueError("Expected the current PIE world")
    prefix = expected_world.get_path_name() + ":PersistentLevel."
    if not actor_path.startswith(prefix) or not class_path or not tag:
        raise ValueError("Expected an exact PIE spawn path, preflight class path and fixture tag")

    exact, tagged = [], []
    fixture_tag = unreal.Name(tag)
    for actor in unreal.GameplayStatics.get_all_actors_of_class(expected_world, unreal.Actor):
        if actor.get_path_name() == actor_path:
            exact.append(actor)
        if actor.actor_has_tag(fixture_tag):
            tagged.append(actor)

    candidate = exact[0] if len(exact) == 1 else None
    actual_class = candidate.get_class().get_path_name() if candidate is not None else None
    world_ok = candidate is not None and candidate.get_world() == expected_world
    tag_ok = len(tagged) == 1 and candidate is not None and tagged[0] == candidate
    if not world_ok or actual_class != class_path or not tag_ok:
        raise ValueError(
            f"Fixture {actor_path}: exact_count={len(exact)}, world_ok={world_ok}, "
            f"class={actual_class!r}, expected_class={class_path!r}, tag={tag!r}, "
            f"tag_count={len(tagged)}, tagged_paths={[a.get_path_name() for a in tagged[:3]]}"
        )
    return candidate


def probe_contact_sensor_controls(expected_world, source, external_target, own_target, *,
                                  clear_transform, external_transform, own_transform, object_types):
    """Run three fixed overlap controls without moving components or applying a pose.

    Use only disposable components supplied explicitly in the current PIE world.
    `own_target` is another component on the source actor. The caller prepares
    three locations with the same rotation/scale as the registered source.
    The own target must appear in the raw result but not as external evidence.
    This reports query behavior, not an authenticated gameplay contact batch.
    """
    return _probe_controls(expected_world, (source, external_target, own_target), (
        ("clear", clear_transform, ()),
        ("external", external_transform, (external_target,)),
        ("own", own_transform, (own_target,)),
    ), object_types, stop_on_mismatch=True)


def _probe_controls(expected_world, components, controls, object_types, *, stop_on_mismatch=False):
    import unreal

    editor = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)
    source = components[0]
    external_target = components[1]
    own_target = components[2] if len(components) == 3 else None
    types = tuple(object_types)
    if not types or any(not isinstance(value, unreal.ObjectTypeQuery) for value in types):
        raise ValueError("An explicit nonempty object-type filter is required")
    if (any(not isinstance(c, unreal.PrimitiveComponent) for c in components)
            or any(a == b for i, a in enumerate(components) for b in components[i + 1:])):
        raise ValueError("Expected distinct primitive components")

    def snapshot():
        if expected_world is None or editor.get_game_world() != expected_world:
            raise ValueError("Expected the current PIE world")
        owners = tuple(c.get_owner() for c in components)
        if any(a is None or a.get_world() != expected_world for a in owners):
            raise ValueError("All probe components must belong to the same PIE world")
        if owners[0] == owners[1] or (len(owners) == 3 and owners[0] != owners[2]):
            raise ValueError("Expected an external target and, if provided, a target on the source actor")
        modes = tuple(c.get_collision_enabled() for c in components)
        overlap_events = tuple(c.generate_overlap_events for c in components)
        query_modes = (unreal.CollisionEnabled.QUERY_ONLY, unreal.CollisionEnabled.QUERY_AND_PHYSICS)
        if (modes[0] != unreal.CollisionEnabled.QUERY_ONLY or any(m not in query_modes for m in modes)
                or any(c.is_simulating_physics() for c in components)):
            raise ValueError("Expected a QueryOnly source and non-simulating query targets")
        if any(enabled is not False for enabled in overlap_events):
            raise ValueError("Disable overlap events on the disposable fixtures before probing")
        return (owners, modes, tuple(c.get_collision_object_type() for c in components),
                tuple(_transform_signature(c.get_world_transform()) for c in components), overlap_events)

    baseline = snapshot()
    if any(not isinstance(transform, unreal.Transform) for _, transform, _ in controls):
        raise ValueError("Pass an explicit Unreal transform for each control")
    signatures = tuple(_transform_signature(transform) for _, transform, _ in controls)
    source_signature = baseline[3][0]
    if (not all(scale > 0 for scale in source_signature[2])
            or any(sig[1:] != source_signature[1:] for sig in signatures)
            or len({sig[0] for sig in signatures}) != len(controls)):
        raise ValueError("Controls must differ only in position and preserve source rotation and scale")

    output = []
    for name, transform, expected_components in controls:
        result = unreal.SystemLibrary.component_overlap_components(source, transform, list(types), None, [])
        if snapshot() != baseline:
            raise RuntimeError("Contact-sensor fixture changed during a query")
        # UE's Python binding can encode a native bool return plus one out
        # array as None on false, or as the array alone on true.
        if result is None:
            hit, overlaps = False, ()
        elif isinstance(result, unreal.Array):
            hit, overlaps = True, result
        elif isinstance(result, (tuple, list)) and len(result) == 2 and type(result[0]) is bool:
            hit, overlaps = result
        else:
            raise RuntimeError(f"Unexpected ComponentOverlapComponents result in {name}: {type(result).__name__}")
        if (not isinstance(overlaps, (unreal.Array, tuple, list))
                or any(not isinstance(c, unreal.PrimitiveComponent) for c in overlaps)
                or hit != bool(len(overlaps))):
            raise RuntimeError(f"Inconsistent overlap component list in {name}")
        overlaps = tuple(overlaps)
        evidence = _fixture_contact_evidence(overlaps, external_target, own_target)
        expected_evidence = (ContactEvidence.EXTERNAL_SECTION if external_target in expected_components
                             else ContactEvidence.NONE)
        row = ContactSensorControl(
            name, hit, tuple(c.get_path_name() for c in overlaps),
            overlaps == expected_components and evidence is expected_evidence, evidence.name,
        )
        output.append(row)
        if stop_on_mismatch and not row.matches_expected:
            break
    return tuple(output)
