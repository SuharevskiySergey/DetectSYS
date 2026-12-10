"""Read-only head admission for the stationary suffix-pivot PIE fixture."""

from collections.abc import Callable
from copy import deepcopy
from dataclasses import dataclass
import math

from beholder_point_chain_contact_sensor_probe import _transform_signature, _xyz, require_pie_fixture_actor
from beholder_point_chain_head_bounds_gate import HeadBoundsObservation, ObservedHeadEnvelope, admit_repeated_head_bounds
from beholder_point_chain_unreal_track import _LEG_CLASS, _read_points


_WORLD = '/Game/ThirdPerson/UEDPIE_0_Lvl_ThirdPerson.Lvl_ThirdPerson'
_HEAD = '/Game/BeholderPrototype/BP_Lapa5_Head.BP_Lapa5_Head_C'
_MESHES = {'HeadMesh', 'Eyelid', 'Iris', 'Pupil'}
_BONES = ('Circle_003', 'Circle_004', 'Circle_005')


@dataclass(frozen=True)
class FrozenHeadReadback:
    observation: HeadBoundsObservation
    fixture_frame: tuple


@dataclass(frozen=True)
class FrozenHeadAdmission:
    envelope: ObservedHeadEnvelope
    read_guard_stamp: Callable[[], str]


def make_stock_head_reader(expected_world, *, leg_path, fixture_tag):
    """Return a manual reader for the one identified disposable leg; no scheduling."""
    import unreal

    def require(condition, reason):
        if not condition:
            raise ValueError(reason)

    require(expected_world is not None and expected_world.get_path_name() == _WORLD, "Unexpected PIE fixture world")
    editor = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)
    leg = require_pie_fixture_actor(expected_world, actor_path=leg_path, class_path=_LEG_CLASS, tag=fixture_tag)
    root, mount, module, eye = (leg.get_editor_property(k) for k in ('LegRoot', 'HeadMount', 'HeadModule', 'TrialEyeSphere'))
    head = module.get_editor_property('child_actor')
    require(head is not None and head.get_class().get_path_name() == _HEAD, "Expected the mounted LAPA5 fixture")
    parts = tuple(sorted(head.get_components_by_class(unreal.PrimitiveComponent), key=lambda c: c.get_name()))
    meshes = tuple(c for c in parts if isinstance(c, (unreal.StaticMeshComponent, unreal.SkeletalMeshComponent)))
    require(len(parts) == 5 and len(meshes) == 4 and {c.get_name() for c in meshes} == _MESHES,
            "Unexpected head component inventory")
    mesh = next(c for c in meshes if c.get_name() == 'HeadMesh')
    require(isinstance(mesh, unreal.SkeletalMeshComponent) and isinstance(eye, unreal.SphereComponent),
            "Unexpected skeletal mesh or eye component")
    require(all(mesh.get_bone_index(name) >= 0 for name in _BONES), "Missing evaluated claw bone")

    def frame():
        require(editor.get_game_world() == expected_world and leg.get_world() == expected_world
                and head.get_world() == expected_world and head.get_attach_parent_actor() == leg
                and not head.get_attached_actors(), "PIE fixture changed")
        require(all(c.get_owner() == leg for c in (root, mount, module, eye))
                and tuple(leg.get_editor_property(k) for k in ('LegRoot', 'HeadMount', 'HeadModule', 'TrialEyeSphere'))
                == (root, mount, module, eye) and module.get_editor_property('child_actor') == head
                and root == leg.get_editor_property('root_component') and mount.get_attach_parent() == root
                and module.get_attach_parent() == mount and eye.get_attach_parent() == mount
                and head.get_editor_property('root_component').get_attach_parent() == module,
                "Head attachment identity changed")
        require(tuple(sorted(head.get_components_by_class(unreal.PrimitiveComponent), key=lambda c: c.get_name())) == parts
                and all(c.get_owner() == head for c in parts)
                and all(c.get_collision_enabled() == unreal.CollisionEnabled.NO_COLLISION
                        and not c.is_simulating_physics() for c in (*parts, eye)),
                "Unexpected fixture head inventory or collision state")
        ready, n, points = _read_points(leg)
        require(ready is True and n == 11 and points == tuple((100.0 * i, 0.0, 0.0) for i in range(11)),
                "Expected the straight stationary fixture")
        transforms = tuple(_transform_signature(c.get_world_transform()) for c in (root, mount, module, *parts, eye))
        require(transforms[0] == ((8000, 8000, 8000), (0, 0, 0, 1), (1, 1, 1))
                and math.dist(transforms[1][0], (9000, 8000, 8000)) < .01, "Unexpected root or tip frame")
        angles = tuple(head.get_editor_property(k) for k in ('nail_1', 'nail_2', 'nail_3'))
        require(angles == (0, 0, 0), "This fixture only admits the zero claw command")
        return (leg_path, tuple(c.get_path_name() for c in (*parts, eye)), points, transforms, angles)

    def bones():
        require(all(mesh.get_bone_index(name) >= 0 for name in _BONES), "Missing evaluated claw bone")
        return {name: _transform_signature(mesh.get_socket_transform(name, unreal.RelativeTransformSpace.RTS_WORLD))
                for name in _BONES}

    def read():
        first = frame()
        evaluated = bones()
        bounds = {}
        tip = (9000, 8000, 8000)
        for c in (*meshes, eye):
            center, extent, _ = unreal.SystemLibrary.get_component_bounds(c)
            p, e = _xyz(center), _xyz(extent)
            require(all(math.isfinite(v) for v in p + e) and min(e) > 0, "Invalid component bounds")
            bounds[c.get_path_name()] = (tuple((x - o) - h for x, o, h in zip(p, tip, e)),
                                         tuple((x - o) + h for x, o, h in zip(p, tip, e)))
        require(frame() == first and bones() == evaluated, "Fixture or evaluated pose changed inside one readback")
        observation = HeadBoundsObservation(head.get_path_name(), unreal.GameplayStatics.get_time_seconds(expected_world),
                                            first[-1], bounds, evaluated)
        return FrozenHeadReadback(observation, first)

    return read


def admit_stock_head_sweep(read, captures, *, min_span_s, bounds_tolerance_cm, bone_position_tolerance_cm,
                           bone_rotation_tolerance_deg, bone_scale_tolerance):
    """Build a head envelope and return a strict recheck for before/after scene queries."""
    if (not callable(read) or type(captures) is not tuple or not 3 <= len(captures) <= 8
            or any(type(c) is not FrozenHeadReadback for c in captures)):
        raise ValueError("Expected three to eight manual captures and their reader")
    reference = deepcopy(captures[-1])
    if any(c.fixture_frame != reference.fixture_frame for c in captures):
        raise ValueError("Stationary fixture frame changed between captures")
    last = reference.observation
    envelope = admit_repeated_head_bounds(
        tuple(c.observation for c in captures), fixture_path=last.fixture_path,
        component_paths=tuple(last.component_bounds), bone_names=_BONES,
        min_span_s=min_span_s, bounds_tolerance_cm=bounds_tolerance_cm,
        bone_position_tolerance_cm=bone_position_tolerance_cm,
        bone_rotation_tolerance_deg=bone_rotation_tolerance_deg, bone_scale_tolerance=bone_scale_tolerance,
    )

    def guard():
        current = read()
        # No widening or tolerance after issuing the envelope. Do not compare
        # timestamps for equality: later checks in the same PIE are expected.
        if (type(current) is not FrozenHeadReadback or current.fixture_frame != reference.fixture_frame
                or current.observation.fixture_path != last.fixture_path
                or current.observation.game_time_s < last.game_time_s
                or current.observation.nail_angles_deg != last.nail_angles_deg
                or current.observation.component_bounds != last.component_bounds
                or current.observation.evaluated_bones != last.evaluated_bones):
            raise ValueError("Head no longer matches the admitted evaluated pose")
        return repr((reference.fixture_frame, last.fixture_path, last.component_bounds, last.evaluated_bones))

    guard()
    return FrozenHeadAdmission(envelope, guard)
