"""Frozen section queries on the disposable stock suffix-pivot fixture only."""

from dataclasses import dataclass
import math

from beholder_point_chain_contact_sensor_probe import _transform_signature, _xyz, require_pie_fixture_actor
from beholder_point_chain_suffix_pivot import plan_suffix_pivot_cylinder_queries
from beholder_point_chain_unreal_section_contacts import confirm_trial_sensor_axial_shape
from beholder_point_chain_unreal_track import _LEG_CLASS, _owned_sections, _read_points, prototype_obstacle_object_types


@dataclass(frozen=True)
class FrozenSuffixHit:
    section_index: int
    angle_deg: float
    center_world_cm: tuple
    component_paths: tuple


@dataclass(frozen=True)
class FrozenSuffixReport:
    status: str
    calls: int
    rows: tuple
    reason: str = ""


def probe_stock_suffix_pivot(expected_world, *, leg_path, leg_tag, block_path, block_tag,
                            fixture_suffix_free, joint_bend_limits_deg):
    """At most 12 discrete overlap calls; no ignored actors, setters or motion.

    Caller owns fixture setup and PIE lifetime. This does not check the head,
    later sections, continuous clearance, or support and never returns CLEAR.
    """
    import unreal

    rows, calls = [], 0
    tol = .01  # Axial control budget, not an accepted clearance tolerance.

    def require(condition, reason):
        if not condition:
            raise ValueError(reason)

    def component_stamp(component):
        return (component.get_path_name(), _transform_signature(component.get_world_transform()),
                component.get_collision_enabled(), component.get_collision_object_type(),
                component.is_simulating_physics(), component.generate_overlap_events)

    try:
        require(expected_world is not None
                and expected_world.get_path_name().startswith('/Game/ThirdPerson/UEDPIE_0_Lvl_ThirdPerson.'),
                "Expected the designated temporary PIE map")
        editor = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)
        leg = require_pie_fixture_actor(expected_world, actor_path=leg_path, class_path=_LEG_CLASS, tag=leg_tag)
        cube = require_pie_fixture_actor(expected_world, actor_path=block_path,
                                        class_path='/Script/Engine.StaticMeshActor', tag=block_tag)
        block = cube.get_editor_property('static_mesh_component')
        root = leg.get_editor_property('LegRoot')
        head = leg.get_editor_property('HeadMount')
        ready, n, points = _read_points(leg)
        sections = _owned_sections(leg, expected_world)
        require(ready is True and n == 11 and len(sections) == 10
                and points == tuple((100.0 * i, 0.0, 0.0) for i in range(11)),
                "Unexpected straight fixture layout")
        origin = (8000.0, 8000.0, 8000.0)
        identity = (0.0, 0.0, 0.0, 1.0)
        require(_transform_signature(root.get_world_transform()) == (origin, identity, (1, 1, 1)),
                "Expected a world-aligned unit root at the fixture origin")
        collision, channels = unreal.CollisionEnabled, unreal.CollisionChannel
        require(block.get_owner() == cube and block.get_editor_property('static_mesh').get_path_name()
                == '/Engine/BasicShapes/Cube.Cube', "Expected the exact fixture block component")
        _, (block_center, block_rotation, block_scale), block_mode, channel, sim, _ = component_stamp(block)
        require(block_center == (8450, 8000, 8000) and block_rotation == identity
                and all(abs(x - .1) <= 1e-7 for x in block_scale) and not sim
                and block_mode in (collision.QUERY_ONLY, collision.QUERY_AND_PHYSICS)
                and channel in (channels.ECC_WORLD_STATIC, channels.ECC_WORLD_DYNAMIC),
                "Expected the stationary queryable 10 cm fixture block")

        limits = tuple(section.get_editor_property('RuntimeMaxLength') for section in sections)
        require(limits == (100.0,) * 10, "Unexpected runtime section limits")
        samples = plan_suffix_pivot_cylinder_queries(
            points=points, pivot_index=3, angles_deg=(0, 5, 7.5, 10), length_limits_cm=limits,
            joint_bend_limits_deg=joint_bend_limits_deg, length_roundoff_cm=1e-9,
            fixture_suffix_free=fixture_suffix_free,
        )
        sources = {i: sections[i].get_editor_property('ContactCylinder') for i in (3, 4, 5)}

        def scene_stamp():
            require(editor.get_game_world() == expected_world, "PIE world changed")
            require(tuple(leg.get_editor_property('Sections')) == sections, "Section inventory changed")
            require(all(sections[i].get_editor_property('ContactCylinder') == c for i, c in sources.items())
                    and cube.get_editor_property('static_mesh_component') == block
                    and leg.get_editor_property('LegRoot') == root and leg.get_editor_property('HeadMount') == head,
                    "Fixture component identity changed")
            return (_read_points(leg), _transform_signature(root.get_world_transform()),
                    _transform_signature(head.get_world_transform()), component_stamp(block),
                    tuple((component_stamp(c), sections[i].get_editor_property('CurrentLength'),
                           sections[i].get_editor_property('RuntimeMaxLength'),
                           sections[i].get_editor_property('bContactSensorEnabled')) for i, c in sources.items()))

        baseline = scene_stamp()
        initial = {}
        for i, source in sources.items():
            section = sections[i]
            tr = source.get_world_transform()
            visual = section.get_editor_property('Cylinder')
            sig = _transform_signature(tr)
            require(isinstance(source, unreal.StaticMeshComponent) and source.get_owner() == section
                    and source != visual and visual.get_owner() == section
                    and source.get_editor_property('static_mesh').get_path_name() == '/Engine/BasicShapes/Cylinder.Cylinder'
                    and source.get_collision_object_type() == channels.ECC_BEHOLDER_SECTION_SENSOR
                    and source.get_collision_enabled() == collision.QUERY_ONLY
                    and not source.is_simulating_physics() and not source.generate_overlap_events
                    and section.get_editor_property('bContactSensorEnabled') is True
                    and section.get_editor_property('CurrentLength') == 100
                    and sig == _transform_signature(visual.get_world_transform())
                    and all(abs(a - b) <= 1e-7 for a, b in zip(sig[2], (.1, .1, 1.0)))
                    and abs(math.hypot(*sig[1]) - 1) <= 1e-6,
                    f"Section {i}: unexpected query cylinder")
            for local_z, point in ((-50, points[i]), (50, points[i + 1])):
                expected = tuple(a + b for a, b in zip(origin, point))
                require(math.dist(_xyz(tr.transform_location(unreal.Vector(0, 0, local_z))), expected) <= tol,
                        f"Section {i}: cylinder axis or endpoints do not match")
            initial[i] = sig
            require(confirm_trial_sensor_axial_shape(source, 100, tolerance_cm=tol) is True,
                    f"Section {i}: unconfirmed registered axial shape")
            require(scene_stamp() == baseline, "Fixture changed during source readback")

        filters = list(prototype_obstacle_object_types())
        for sample in samples:
            require(scene_stamp() == baseline, "Fixture changed before overlap")
            source = sources[sample.section_index]
            pose = source.get_world_transform()  # Construct a local query value; never set a component transform.
            center = tuple(a + b for a, b in zip(origin, sample.center_local_cm))
            x, y, z, w = initial[sample.section_index][1]
            half = math.radians(sample.world_aligned_yaw_delta_deg) / 2
            s, c = math.sin(half), math.cos(half)
            pose.translation = unreal.Vector(*center)
            pose.rotation = unreal.Quat(c*x - s*y, c*y + s*x, c*z + s*w, c*w - s*z)
            require(math.dist(_xyz(pose.transform_location(unreal.Vector(0, 0, -50))),
                              (center[0] - 50 * math.cos(2 * half), center[1] - 50 * math.sin(2 * half), center[2])) <= tol,
                    "Query rotation does not match planned cylinder axis")
            calls += 1
            raw = unreal.SystemLibrary.component_overlap_components(source, pose, filters, None, [])
            require(scene_stamp() == baseline, "Fixture changed during overlap")
            if raw is None:
                hits = ()
            elif isinstance(raw, unreal.Array) and len(raw):
                hits = tuple(raw)
            elif (isinstance(raw, (tuple, list)) and len(raw) == 2 and type(raw[0]) is bool
                  and isinstance(raw[1], (unreal.Array, tuple, list)) and raw[0] == bool(len(raw[1]))):
                hits = tuple(raw[1])
            else:
                raise ValueError("Unexpected component overlap result")
            require(all(isinstance(c, unreal.PrimitiveComponent) and c.get_owner().get_world() == expected_world
                        for c in hits), "Invalid overlap component or world")
            paths = tuple(c.get_path_name() for c in hits)
            require(len(set(paths)) == len(paths), "Duplicate overlap component")
            rows.append(FrozenSuffixHit(sample.section_index, sample.angle_deg, center, paths))
            if any(hit != block for hit in hits) or (hits and sample.section_index != 4):
                return FrozenSuffixReport("PREDICTED_BLOCK", calls, tuple(rows), "Unexpected component/section pair")
            expected_hit = sample.section_index == 4 and sample.angle_deg in (0, 5)
            if bool(hits) != expected_hit:
                return FrozenSuffixReport("UNEXPECTED_SAMPLE", calls, tuple(rows), "Mismatch against fixed nominal controls")
    except (AttributeError, OverflowError, RuntimeError, TypeError, ValueError) as error:
        return FrozenSuffixReport("UNKNOWN", calls, tuple(rows), str(error))
    return FrozenSuffixReport("DISCRETE_CONTROLS_MATCHED", calls, tuple(rows))
