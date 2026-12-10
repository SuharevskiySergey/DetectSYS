"""Read-only section contact observations on explicitly admitted PIE fixtures."""

import math

from beholder_point_chain_blueprint_track import MAX_CANDIDATE_POINT_COUNT
from beholder_point_chain_contact_policy import ContactEvidence
from beholder_point_chain_contact_sensor_probe import _transform_signature, _xyz, require_pie_fixture_actor
from beholder_point_chain_section_contacts import (
    SectionContactFrame, SectionContactReport, SectionContactSource, collect_section_contacts,
)
from beholder_point_chain_unreal_track import (
    _LEG_CLASS, _SECTION_CLASS, _owned_sections, _read_points, prototype_obstacle_object_types,
)


_PREFIX = "/Game/BeholderPrototype/PointChain/"
_LEG = _PREFIX + "BP_BeholderPointLegSensorTrial.BP_BeholderPointLegSensorTrial_C"
_SECTION = _PREFIX + "BP_BeholderSectionSensorTrial.BP_BeholderSectionSensorTrial_C"
_CYLINDER = "/Engine/BasicShapes/Cylinder.Cylinder"
_HEAD = "/Game/BeholderPrototype/BP_Lapa5_Head.BP_Lapa5_Head_C"


def confirm_trial_sensor_axial_shape(sensor, length_cm, *, tolerance_cm):
    """Read both convex end faces of the stock cylinder at a fixed trial pose.

    The axial check is not proof of the radial profile or overlap filtering.
    A failed measurement raises with its side and residuals; do not retry.
    """
    import unreal

    gap = 10.0
    if (type(tolerance_cm) not in (float, int) or not 0 < tolerance_cm < gap
            or type(length_cm) not in (float, int) or not math.isfinite(length_cm) or length_cm < 0):
        raise ValueError("Expected finite section length and an explicit axial tolerance below 10 cm")
    mode = sensor.get_collision_enabled()
    if length_cm == 0:
        return mode == unreal.CollisionEnabled.NO_COLLISION
    if mode != unreal.CollisionEnabled.QUERY_ONLY:
        raise ValueError("Nonzero axial sensor is not QueryOnly")

    tr = sensor.get_world_transform()
    base = _transform_signature(tr)
    center = base[0]
    for sign in (1, -1):
        end = _xyz(tr.transform_location(unreal.Vector(0, 0, sign * 50)))
        axis = tuple(b - a for a, b in zip(center, end))
        half_extent = math.hypot(*axis)
        if not 0 < half_extent < math.inf or abs(2 * half_extent - length_cm) > tolerance_cm:
            raise ValueError(f"Sensor side {sign:+}: axial scale does not match section length")
        point = tuple(p + gap * (v / half_extent) for p, v in zip(end, axis))
        if abs(math.dist(point, end) - gap) > tolerance_cm:
            raise ValueError(f"Sensor side {sign:+}: axial measurement point is not representable")
        result = sensor.get_closest_point_on_collision(unreal.Vector(*point))
        if (not isinstance(result, tuple) or len(result) != 2 or type(result[0]) not in (float, int)
                or not isinstance(result[1], unreal.Vector)):
            raise ValueError(f"Sensor side {sign:+}: unexpected closest-point response")
        distance, closest = result
        error = math.dist(_xyz(closest), end)
        if not (0 < distance < math.inf and abs(distance - gap) <= tolerance_cm and error <= tolerance_cm):
            raise ValueError(f"Sensor side {sign:+}: distance={distance:g}, end residual={error:g} cm")
        if (_transform_signature(sensor.get_world_transform()) != base
                or sensor.get_collision_enabled() != mode):
            raise ValueError(f"Sensor side {sign:+}: sensor changed during axial readback")
    return True


def observe_trial_section_contacts(expected_world, leg, *, point_count, own_components,
                                   external_components, confirm_sensor_state):
    """Observe one fixed pose, with exact component references and no implicit targets.

    The fixture supplies the full own/external inventory and a read-only live
    `confirm_sensor_state(component, length)` gate, called once immediately
    before each nonzero overlap. For zero, verify NoCollision without querying.
    Uses the baseline WorldStatic/WorldDynamic policy for this fixture only.
    """
    return _observe_section_contacts(
        expected_world, leg, point_count=point_count, own_components=own_components,
        external_components=external_components, confirm_sensor_state=confirm_sensor_state,
        stock_manifest=None,
    )


def observe_stock_section_contacts(expected_world, *, leg_path, fixture_tag, point_count,
                                   external_components, confirm_sensor_state):
    """Observe a tagged, explicitly spawned stock leg in PIE; never enable or move it.

    Section sources must already be opted in. The rim and mounted head are own
    components, not external targets; the head itself is not a sensor source.
    """
    import unreal

    def manifest(leg):
        root = leg.get_editor_property("LegRoot")
        mount = leg.get_editor_property("HeadMount")
        module = leg.get_editor_property("HeadModule")
        rim = leg.get_editor_property("TrialSocketRim")
        eye = leg.get_editor_property("TrialEyeSphere")
        if (not isinstance(module, unreal.ChildActorComponent)
                or not isinstance(rim, unreal.StaticMeshComponent) or not isinstance(eye, unreal.SphereComponent)
                or any(c is None or c.get_owner() != leg for c in (root, mount, module, rim, eye))
                or root != leg.get_editor_property("root_component") or mount.get_attach_parent() != root
                or module.get_attach_parent() != mount or eye.get_attach_parent() != mount
                or rim.get_attach_parent() != root):
            raise ValueError("Unexpected socket, eye or head module binding")
        head = module.get_editor_property("child_actor")
        if (head is None or head.get_world() != expected_world or head.get_class().get_path_name() != _HEAD
                or head.get_attach_parent_actor() != leg
                or head.get_editor_property("root_component").get_attach_parent() != module):
            raise ValueError("Expected the exact mounted LAPA5 child actor")
        actors = (leg, head, *_owned_sections(leg, expected_world))
        result = tuple(c for actor in actors for c in actor.get_components_by_class(unreal.PrimitiveComponent)
                       if c.get_owner() == actor)
        if rim not in result or eye not in result or not any(c.get_owner() == head for c in result):
            raise ValueError("Incomplete own-component inventory")
        return tuple(sorted(result, key=lambda c: c.get_path_name()))

    try:
        leg = require_pie_fixture_actor(expected_world, actor_path=leg_path, class_path=_LEG_CLASS, tag=fixture_tag)
        return _observe_section_contacts(
            expected_world, leg, point_count=point_count, own_components=manifest(leg),
            external_components=external_components, confirm_sensor_state=confirm_sensor_state,
            stock_manifest=manifest,
        )
    except (AttributeError, OverflowError, RuntimeError, TypeError, ValueError) as error:
        return SectionContactReport(ContactEvidence.UNKNOWN, (), str(error))


def _observe_section_contacts(expected_world, leg, *, point_count, own_components,
                              external_components, confirm_sensor_state, stock_manifest):
    import unreal

    def require(condition, reason):
        if not condition:
            raise ValueError(reason)

    ed = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)
    cc = unreal.CollisionChannel
    mode = unreal.CollisionEnabled
    types = prototype_obstacle_object_types()
    components = {}
    source_objects = {}
    leg_class, section_class = (_LEG, _SECTION) if stock_manifest is None else (_LEG_CLASS, _SECTION_CLASS)

    def alive(actor):
        return isinstance(actor, unreal.Actor) and actor.get_world() == expected_world

    def component_stamp(c):
        owner = c.get_owner()
        require(alive(owner), "Component owner is not in the fixture world")
        return (c.get_path_name(), owner.get_path_name(), _transform_signature(c.get_world_transform()),
                str(c.get_collision_enabled()), str(c.get_collision_object_type()),
                c.generate_overlap_events, c.is_simulating_physics())

    def belongs_to_fixture(actor):
        # Keep this traversal bounded and reject malformed or foreign ancestry.
        for _ in range(32):
            if actor is None:
                return False
            require(alive(actor), "Invalid fixture ancestry")
            if actor == leg:
                return True
            actor = actor.get_attach_parent_actor()
        raise ValueError("Fixture ancestry exceeded the diagnostic limit")

    def read_frame():
        require(ed.get_game_world() == expected_world and alive(leg), "PIE fixture is no longer live")
        ready, count, points = _read_points(leg)
        sections = tuple(leg.get_editor_property("Sections"))
        root = leg.get_editor_property("LegRoot")
        require(ready is True and count == point_count == len(points) and len(sections) == count - 1
                and root.get_owner() == leg and root == leg.get_editor_property("root_component"),
                "Incomplete leg pose or section inventory")
        require(all(math.isfinite(v) for point in points for v in point), "Nonfinite leg pose")
        if stock_manifest is not None:
            require(stock_manifest(leg) == own_components, "Stock leg component inventory changed")
        sources, stamps = [], []
        for i, section in enumerate(sections):
            require(alive(section) and section.get_owner() == leg and section.get_attach_parent_actor() == leg
                    and section.get_class().get_path_name() == section_class, f"Section {i}: wrong instance")
            if stock_manifest is not None:
                require(section.get_editor_property("bContactSensorEnabled") is True,
                        f"Section {i}: sensor was not explicitly enabled")
            section_root = section.get_editor_property("root_component")
            sensor = section.get_editor_property("ContactCylinder")
            visual = section.get_editor_property("Cylinder")
            length = section.get_editor_property("CurrentLength")
            start, end = points[i:i + 2]
            require(section.get_editor_property("bInitialized") is True
                    and _xyz(section.get_editor_property("StartPoint")) == start
                    and _xyz(section.get_editor_property("EndPoint")) == end
                    and math.isfinite(length) and length >= 0 and (length == 0) == (start == end),
                    f"Section {i}: inconsistent endpoints or length")
            require(sensor != visual and all(isinstance(c, unreal.StaticMeshComponent)
                    and c.get_owner() == section and c.get_attach_parent() == section_root
                    and c.get_editor_property("static_mesh").get_path_name() == _CYLINDER
                    for c in (visual, sensor)), f"Section {i}: incorrect cylinder binding")
            ss, vs = component_stamp(sensor), component_stamp(visual)
            require(sensor.get_collision_object_type() == cc.ECC_BEHOLDER_SECTION_SENSOR
                    and sensor.get_collision_enabled() == (mode.QUERY_ONLY if length else mode.NO_COLLISION)
                    and visual.get_collision_enabled() == mode.NO_COLLISION and ss[5:] == (False, False)
                    and sensor.get_editor_property("body_instance").get_editor_property("auto_weld") is False
                    and sensor.get_editor_property("visible") is False
                    and (not length or ss[2] == vs[2]), f"Section {i}: unexpected sensor configuration")
            require(ss[0] in own_paths and components[ss[0]] == sensor
                    and source_objects.setdefault(ss[0], sensor) == sensor, f"Section {i}: unknown sensor identity")
            sources.append(SectionContactSource(ss[0], length, True))
            stamps.append((section.get_path_name(), ss, vs))
        target_stamps = []
        for path, component in components.items():
            require(belongs_to_fixture(component.get_owner()) == (path in own_manifest),
                    f"Component ownership does not match manifest: {path}")
            if path not in own_manifest:
                require(component.get_collision_object_type() in (cc.ECC_WORLD_STATIC, cc.ECC_WORLD_DYNAMIC)
                        and component.get_collision_enabled() in (mode.QUERY_ONLY, mode.QUERY_AND_PHYSICS),
                        f"Expected an external target in the fixture query filter: {path}")
            target_stamps.append(component_stamp(component))
        key = repr((expected_world.get_path_name(), leg.get_path_name(),
                    _transform_signature(root.get_world_transform()), points, stamps, target_stamps))
        return SectionContactFrame(key, tuple(sources))

    def query(source):
        sensor = source_objects[source.path]
        frame_before_shape = read_frame()
        try:
            require(confirm_sensor_state(sensor, source.length_cm) is True, "Shape was not confirmed")
        except (AttributeError, OverflowError, RuntimeError, TypeError, ValueError) as error:
            raise ValueError(f"{source.path}: {error}") from error
        require(read_frame() == frame_before_shape, "Fixture changed during sensor shape verification")
        raw = unreal.SystemLibrary.component_overlap_components(
            sensor, sensor.get_world_transform(), list(types), None, [],
        )
        if raw is None:
            hit, overlaps = False, ()
        elif isinstance(raw, unreal.Array):
            hit, overlaps = True, raw
        elif (isinstance(raw, (tuple, list)) and len(raw) == 2 and type(raw[0]) is bool
              and isinstance(raw[1], (unreal.Array, tuple, list))):
            hit, overlaps = raw
        else:
            raise ValueError("Unexpected overlap result encoding")
        require(hit == bool(len(overlaps)), "Inconsistent overlap result")
        paths = []
        for c in overlaps:
            require(isinstance(c, unreal.PrimitiveComponent) and alive(c.get_owner()), "Invalid overlap component")
            path = c.get_path_name()
            require(path not in components or components[path] == c, "Overlap component identity changed")
            paths.append(path)  # Unknown paths reach the collector and are retained in its report.
        return tuple(paths)

    try:
        require(expected_world is not None and ed.get_game_world() == expected_world and alive(leg)
                and leg.get_class().get_path_name() == leg_class, "Wrong PIE fixture leg class")
        require(type(point_count) is int and 2 <= point_count <= MAX_CANDIDATE_POINT_COUNT
                and callable(confirm_sensor_state),
                "Explicit point count and sensor readiness verifier required")
        inventories = []
        for group in (own_components, external_components):
            require(type(group) is tuple, "Use explicit tuples of fixture components")
            paths = []
            for c in group:
                require(isinstance(c, unreal.PrimitiveComponent) and alive(c.get_owner()), "Invalid fixture component")
                path = c.get_path_name()
                require(path not in components, "Duplicate or ambiguous fixture identity")
                components[path] = c
                paths.append(path)
            inventories.append(tuple(paths))
        own_paths, external_paths = inventories
        own_manifest = frozenset(own_paths)
        return collect_section_contacts(point_count=point_count, read_frame=read_frame, query=query,
                                        own_paths=own_paths, external_paths=external_paths)
    except (AttributeError, OverflowError, RuntimeError, TypeError, ValueError) as error:
        return SectionContactReport(ContactEvidence.UNKNOWN, (), str(error))
