"""Scoped assembled preview draft; begin/cleanup only exercised, assembly UNRUN.

Authorized attempt stopped because native component-add could not resolve the
transient actor. Actor cleaned; no rig evaluation/screenshot. Do not retry without
new permission; see docs/Lapa5IsolatedHeadPreviewAttempt.md.
"""

import importlib.util
import json
from pathlib import Path

import unreal

_shell = None
_source = None
_baseline = None
_evaluated = False
_assembly_started = False
FIELDS = ("Opening", "EyelidPosition", "EyelidOverride", "Claw0Position",
          "Claw1Position", "Claw2Position", "Elapsed", "DemoStartTime")


def begin():
    global _shell, _source, _baseline
    if _shell is not None:
        raise RuntimeError("Session exists; no retry")
    _source = unreal.find_object(None, "/Game/ThirdPerson/Lvl_ThirdPerson.Lvl_ThirdPerson:PersistentLevel.BP_Lapa5_Head_C_UAID_10FFE0113390B81203_1891174243")
    if _source is None:
        raise RuntimeError("Exact existing head required for read-only component configuration")
    _baseline = {name: _source.get_editor_property(name) for name in FIELDS}
    path = Path(unreal.Paths.project_dir()) / "tools/preview_lapa5_circular_material.py"
    spec = importlib.util.spec_from_file_location("lapa5_isolated_shell_owned", str(path))
    _shell = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(_shell)
    _shell.begin()
    _shell.pose("open")
    state = _shell._owned._state
    state["actor"].set_actor_label("Lapa5IsolatedHeadPreview")
    state["data"].update(preview_kind="isolated_head", source_values_before=_baseline)
    _shell._owned._record()


def _bone_snapshot(rig, mesh):
    names = ("Circle_004", "Circle_003", "Circle_005")
    rig_names = {str(name) for name in rig.get_element_names(unreal.RigElementType.BONE)}
    def packed(transform):
        t = transform.translation
        q = transform.rotation
        s = transform.scale3d
        return {"translation": [t.x, t.y, t.z], "quaternion": [q.x, q.y, q.z, q.w],
                "scale": [s.x, s.y, s.z]}
    result = {}
    for name in names:
        if name not in rig_names or mesh.get_bone_index(name) < 0:
            raise RuntimeError("Required bone absent: " + name)
        result[name] = {
            "rig_world": packed(rig.get_bone_transform(name, unreal.ControlRigComponentSpace.WORLD_SPACE)),
            "mesh_world": packed(mesh.get_bone_transform(name, unreal.RelativeTransformSpace.RTS_WORLD))}
    instance = mesh.get_anim_instance()
    return {"bones": result, "anim_instance_class": instance.get_class().get_path_name() if instance else None}


def assemble_and_evaluate(components, prepare_with_zero_update=False, measure_bones=False):
    """Consume exact role references returned by OwnedPreviewComponentBuilder.

    Component creation remains a separate explicitly authorized operation.
    This entrypoint does not search for or create missing components.
    prepare_with_zero_update needs explicit permission for TWO updates, not one.
    """
    global _evaluated, _assembly_started
    if _assembly_started:
        raise RuntimeError("Single assembly attempt only; cleanup after failure")
    if _shell is None or _shell._owned._state["actor"] is None:
        raise RuntimeError("No owned preview")
    state = _shell._owned._state
    actor = state["actor"]
    if state["editor"].get_game_world() is not None:
        raise RuntimeError("No PIE")
    if actor.get_path_name() != state["data"]["actor_path"] or actor.get_class() != unreal.StaticMeshActor.static_class():
        raise RuntimeError("Exact owned native actor required")
    _assembly_started = True
    expected = {"iris": unreal.StaticMeshComponent,
                "pupil": unreal.StaticMeshComponent,
                "mesh": unreal.SkeletalMeshComponent,
                "rig": unreal.ControlRigComponent}
    if not isinstance(components, dict) or set(components) != set(expected):
        raise RuntimeError("Exact four preview roles required")
    owned = actor.get_components_by_class(unreal.ActorComponent)
    for name, cls in expected.items():
        target = components.get(name)
        if (not isinstance(target, cls) or target.get_owner() != actor
                or target.get_outer() != actor or target not in owned):
            raise RuntimeError("Missing, mistyped or foreign preview component: " + name)
    if len({component.get_path_name() for component in components.values()}) != 4:
        raise RuntimeError("Distinct components required for all four roles")
    rig = components["rig"]
    # ControlRigComponent.h declares these six lifecycle multicast properties.
    # Python names/bindings remain subject to a separately authorized preflight.
    delegates = ("on_pre_initialize_delegate", "on_post_initialize_delegate",
                 "on_pre_construction_delegate", "on_post_construction_delegate",
                 "on_pre_forwards_solve_delegate", "on_post_forwards_solve_delegate")
    bindings = {name: rig.get_editor_property(name).is_bound() for name in delegates}
    if any(bindings.values()):
        raise RuntimeError("Callback isolation not established")
    rig.set_component_tick_enabled(False)
    rig.set_editor_property("update_rig_on_tick", False)
    rig.set_editor_property("update_in_editor", False)
    for source_name, target_name in (("Iris", "iris"), ("Pupil", "pupil"),
                                     ("HeadMesh", "mesh"), ("HeadRig", "rig")):
        source = _source.get_editor_property(source_name)
        target = components[target_name]
        target.set_editor_property("relative_location", source.get_editor_property("relative_location"))
        target.set_editor_property("relative_rotation", source.get_editor_property("relative_rotation"))
        target.set_editor_property("relative_scale3d", source.get_editor_property("relative_scale3d"))
        target.set_component_tick_enabled(False)
        if isinstance(target, unreal.PrimitiveComponent):
            target.set_collision_enabled(unreal.CollisionEnabled.NO_COLLISION)
            for index in range(source.get_num_materials()):
                target.set_material(index, source.get_material(index))
        if isinstance(target, unreal.StaticMeshComponent):
            target.set_static_mesh(source.get_editor_property("static_mesh"))
        if isinstance(target, unreal.SkeletalMeshComponent):
            target.set_skeletal_mesh_asset(source.get_skeletal_mesh_asset())
    rig.set_control_rig_class(_source.get_editor_property("HeadRig").get_editor_property("control_rig_class"))
    rig.add_mapped_skeletal_mesh(components["mesh"], [], [])
    if any(rig.get_editor_property(name).is_bound() for name in delegates):
        raise RuntimeError("Unexpected callbacks after initialization")
    state["data"]["explicit_update_calls"] = 0
    if prepare_with_zero_update:
        for index in range(3):
            rig.set_control_float("Claw" + str(index), 0.0)
        _evaluated = True
        state["data"].update(stage="before_preparatory_update", explicit_update_calls=1)
        _shell._owned._record()
        rig.update(0.0)
        state["data"]["preparatory_controls"] = {
            "Claw" + str(i): rig.get_control_float("Claw" + str(i)) for i in range(3)}
    for index in range(3):
        rig.set_control_float("Claw" + str(index), 1.0)
    if any(rig.get_editor_property(name).is_bound() for name in delegates):
        raise RuntimeError("Unexpected callbacks after initialization")
    before = {"Claw" + str(i): rig.get_control_float("Claw" + str(i)) for i in range(3)}
    state["data"]["controls_before_target_update"] = before
    if measure_bones:
        state["data"]["bones_before_target_update"] = _bone_snapshot(rig, components["mesh"])
    _shell._owned._record()
    if any(value != 1.0 for value in before.values()):
        raise RuntimeError("Target controls did not accept1; no target solve")
    state["data"].update(stage="before_single_evaluation", delegate_bindings=bindings)
    _shell._owned._record()
    _evaluated = True  # Do not repeat if update fails part-way.
    state["data"]["explicit_update_calls"] += 1
    _shell._owned._record()
    rig.update(0.0)
    state["data"].update(stage="isolated_evaluated",
                          control_values={"Claw" + str(i): rig.get_control_float("Claw" + str(i)) for i in range(3)})
    if measure_bones:
        state["data"]["bones_after_target_update"] = _bone_snapshot(rig, components["mesh"])
    _shell._owned._record()
    if any(value != 1.0 for value in state["data"]["control_values"].values()):
        raise RuntimeError("Target controls lost after solve; no retry")
    print(json.dumps({"evaluated": True, "actor": actor.get_path_name(),
                      "receipt": str(state["receipt"]), "controls": state["data"]["control_values"]}))


def cleanup():
    if _shell is None:
        raise RuntimeError("No owned preview")
    state = _shell._owned._state
    try:
        after = {name: _source.get_editor_property(name) for name in FIELDS}
        state["data"].update(source_values_after=after, source_values_unchanged=after == _baseline)
    finally:
        # Failure to inspect a stale source must not strand the owned preview.
        _shell.cleanup()
