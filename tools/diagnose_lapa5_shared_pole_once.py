"""One authorized scenario COMPLETED; target pose NOT retained. No auto rerun.

Receipt Saved/Lapa5SharedPoleDiagnostic_2c5c0c386668495586f767d3008d8c1e.json.
Exactly two explicit updates. Rig targets initially matched then later returned
to initial transforms; mesh contacts stayed near R25. Cause not established.
New use needs fresh permission; this is not an installed production controller.

No import-time editor work. Caller controls realtime/throttle externally and
must restore them even if this script fails. Never assign to the source head.
"""

import hashlib
import importlib.util
import json
import math
from pathlib import Path
import uuid

import unreal


STATE = None
BONES = ("Circle_004", "Circle_003", "Circle_005")
DELEGATES = ("on_pre_initialize_delegate", "on_post_initialize_delegate",
             "on_pre_construction_delegate", "on_post_construction_delegate",
             "on_pre_forwards_solve_delegate", "on_post_forwards_solve_delegate")
FIELDS = ("Opening", "EyelidPosition", "Claw0Position", "Claw1Position",
          "Claw2Position", "EyelidOverride", "Elapsed", "bAutoDemo")


def xyz(v):
    return (v.x, v.y, v.z)


def record():
    STATE["receipt"].write_text(json.dumps(STATE["data"], indent=2), encoding="utf-8")


def source_fields():
    return {name: STATE["source"].get_editor_property(name) for name in FIELDS}


def hashes():
    return {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in STATE["protected"]}


def begin():
    global STATE
    if STATE is not None:
        raise RuntimeError("Single attempt; state already exists")
    editor = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)
    if editor.get_game_world() is not None:
        raise RuntimeError("PIE active")
    source = unreal.find_object(None, "/Game/ThirdPerson/Lvl_ThirdPerson.Lvl_ThirdPerson:PersistentLevel.BP_Lapa5_Head_C_UAID_10FFE0113390B81203_1891174243")
    if source is None:
        raise RuntimeError("Exact source missing")
    root = Path(unreal.Paths.project_dir()).resolve()
    fixture_path = root / "tools/fixtures/lapa5_claw_vertices.json"
    fixture_bytes = fixture_path.read_bytes()
    fixture = json.loads(fixture_bytes.decode("utf-8"))
    spec = importlib.util.spec_from_file_location("owned_shared_pole_handles", str(root / "tools/lapa5_preview_component_handles.py"))
    helper = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(helper)
    protected = [root / p for p in (
        "Content/BeholderPrototype/BP_Lapa5_Head.uasset",
        "Content/BeholderPrototype/CR_Lapa5_Head.uasset",
        "Content/BeholderPrototype/SKM_Lapa5_Head.uasset",
        "Content/BeholderPrototype/SKEL_Lapa5_Head.uasset",
        "Content/BeholderPrototype/SM_Lapa5_EyelidShell.uasset",
        "Content/BeholderPrototype/Materials/M_Lapa5_EyelidGeometry.uasset",
        "Content/BeholderPrototype/Materials/M_EyeLid_Prototype.uasset",
        "Content/BeholderPrototype/Materials/M_Lapa5_AttachmentPlane_Preview.uasset",
        "Content/ThirdPerson/Lvl_ThirdPerson.umap")]
    STATE = {"source": source, "editor": editor,
             "actors": unreal.get_editor_subsystem(unreal.EditorActorSubsystem),
             "camera": editor.get_level_viewport_camera_info(), "actor": None,
             "protected": protected, "fixture": fixture,
             "receipt": root / "Saved" / ("Lapa5SharedPoleDiagnostic_" + uuid.uuid4().hex + ".json"),
             "data": {"stage": "before_spawn", "updates": 0,
                      "fixture_sha256": hashlib.sha256(fixture_bytes).hexdigest(),
                      "limitations": ["Historical fixture, not fresh skin export",
                                       "Candidate local+Z/R27 shared pole, not accepted calibration",
                                       "No lid material/attack/transition/collision verification"]}}
    s = STATE
    s["data"]["hashes_before"] = hashes()
    s["data"]["source_before"] = source_fields()
    record()
    try:
        actor = s["actors"].spawn_actor_from_class(unreal.Actor, unreal.Vector(0, 0, 4000), unreal.Rotator(), True)
        if actor is None:
            raise RuntimeError("Spawn failed")
        s["actor"] = actor
        s["data"]["actor_path"] = actor.get_path_name()
        actor.set_actor_label("Lapa5SharedPoleDiagnostic")
        actor.set_editor_property("tags", [unreal.Name("mcp.placement.ok")])
        actor.set_actor_tick_enabled(False)
        sub = unreal.get_engine_subsystem(unreal.SubobjectDataSubsystem)
        for role, cls in (("mesh", unreal.SkeletalMeshComponent), ("rig", unreal.ControlRigComponent)):
            handles = sub.k2_gather_subobject_data_for_instance(actor)
            params = unreal.AddNewSubobjectParams()
            params.set_editor_property("parent_handle", helper.exact_actor_handle(handles, actor))
            params.set_editor_property("new_class", cls)
            params.set_editor_property("blueprint_context", None)
            params.set_editor_property("conform_transform_to_parent", False)
            handle, reason = sub.add_new_subobject(params)
            component = helper.exact_component(handle, actor, cls)
            component.set_component_tick_enabled(False)
            component.set_editor_property("relative_location", unreal.Vector(0, 0, 0))
            component.set_editor_property("relative_rotation", unreal.Rotator())
            component.set_editor_property("relative_scale3d", unreal.Vector(.25, .25, .25))
            s[role] = component
        mesh, rig = s["mesh"], s["rig"]
        for component in (mesh, rig):
            if component.get_owner() != actor or component not in actor.get_components_by_class(unreal.ActorComponent):
                raise RuntimeError("Reconstruction ownership drift")
        mesh.set_skeletal_mesh_asset(source.get_editor_property("HeadMesh").get_skeletal_mesh_asset())
        mesh.set_collision_enabled(unreal.CollisionEnabled.NO_COLLISION)
        mesh.set_update_animation_in_editor(False)
        rig.set_editor_property("update_rig_on_tick", False)
        rig.set_editor_property("update_in_editor", False)
        rig.set_editor_property("enable_lazy_evaluation", False)
        rig.set_editor_property("reset_transform_before_tick", False)
        if any(rig.get_editor_property(n).is_bound() for n in DELEGATES):
            raise RuntimeError("Owned lifecycle delegates bound")
        rig.set_control_rig_class(source.get_editor_property("HeadRig").get_editor_property("control_rig_class"))
        rig.add_mapped_skeletal_mesh(mesh, [], [])
        if any(rig.get_editor_property(n).is_bound() for n in DELEGATES):
            raise RuntimeError("Unexpected owned delegates")
        s["data"].update(stage="assembled_no_explicit_updates", mesh=mesh.get_path_name(), rig=rig.get_path_name())
        record()
        print(json.dumps({"receipt": str(s["receipt"]), "mesh": mesh.get_path_name(), "rig": rig.get_path_name()}))
    except Exception:
        cleanup()
        raise


def set_target():
    s = STATE
    if s["data"]["updates"] != 0:
        raise RuntimeError("Single preparation/target sequence only")
    if s["editor"].get_game_world() is not None:
        raise RuntimeError("PIE active")
    rig = s["rig"]
    # One warmup completes pending construction before setting target bones.
    rig.update(0.0)
    s["data"]["updates"] = 1
    for i in range(3):
        rig.set_control_float("Claw" + str(i), 0.0)
    asset = unreal.load_asset("/Game/BeholderPrototype/CR_Lapa5_Head")
    center = asset.hierarchy.get_global_transform(unreal.RigElementKey(name="Sphere", type=unreal.RigElementType.BONE), initial=True).translation
    pole = (center.x*.25, center.y*.25, center.z*.25+27.0)
    baseline, deltas, targets = {}, {}, {}
    for bone, index in zip(BONES, (2, 0, 3)):
        initial = asset.hierarchy.get_global_transform(unreal.RigElementKey(name=bone, type=unreal.RigElementType.BONE), initial=True)
        points = [tuple(v*.25 for v in xyz(initial.transform_location(unreal.Vector(*p)))) for p in s["fixture"]["bones"][bone]]
        baseline[bone] = points
        delta = tuple(t-p for t, p in zip(pole, points[index]))
        deltas[bone] = delta
        target = unreal.Transform()
        target.set_editor_property("translation", unreal.Vector(initial.translation.x+4*delta[0], initial.translation.y+4*delta[1], initial.translation.z+4*delta[2]))
        target.set_editor_property("rotation", initial.rotation)
        target.set_editor_property("scale3d", initial.scale3d)
        targets[bone] = xyz(target.translation)
        rig.set_bone_transform(bone, target, unreal.ControlRigComponentSpace.RIG_SPACE, 1.0, True)
    s["baseline"], s["pole"] = baseline, pole
    # Existing offset graph runs at angle0: identity, no second calibration.
    rig.update(0.0)
    s["data"]["updates"] = 2
    s["data"].update(stage="target_published_pending_mesh_animation", target_pole=pole,
                      closed_deltas=deltas, target_rig_origins=targets,
                      controls={"Claw"+str(i): rig.get_control_float("Claw"+str(i)) for i in range(3)})
    s["data"]["rig_origins_after_update"] = {b: xyz(rig.get_bone_transform(b, unreal.ControlRigComponentSpace.RIG_SPACE).translation) for b in BONES}
    s["mesh"].set_component_tick_enabled(True)
    s["mesh"].set_update_animation_in_editor(True)
    record()
    print(json.dumps(s["data"]))


def measure():
    s = STATE
    mesh = s["mesh"]
    try:
        rows = []
        for bone, index in zip(BONES, (2, 0, 3)):
            if mesh.get_bone_index(bone) < 0:
                raise RuntimeError("Mapped mesh bone missing")
            transform = mesh.get_bone_transform(bone, unreal.RelativeTransformSpace.RTS_WORLD)
            points = [tuple(v-o for v, o in zip(xyz(transform.transform_location(unreal.Vector(*p))), (0, 0, 4000))) for p in s["fixture"]["bones"][bone]]
            baseline = s["baseline"][bone]
            expected = [tuple(v+d for v, d in zip(p, s["data"]["closed_deltas"][bone])) for p in baseline]
            rows.append({"bone": bone, "contact": points[index], "pole_error_eyelid_cm": math.dist(points[index], s["pole"]),
                         "max_vertex_target_error_cm": max(math.dist(a, b) for a, b in zip(points, expected)),
                         "max_pairwise_length_change_cm": max(abs(math.dist(points[i], points[j])-math.dist(baseline[i], baseline[j])) for i in range(4) for j in range(i+1, 4))})
        s["data"].update(stage="measured", rows=rows)
        record()
        print(json.dumps({"receipt": str(s["receipt"]), "rows": rows}))
    finally:
        mesh.set_update_animation_in_editor(False)
        mesh.set_component_tick_enabled(False)


def cleanup():
    s = STATE
    if s is None:
        return
    if "mesh" in s:
        s["mesh"].set_update_animation_in_editor(False)
        s["mesh"].set_component_tick_enabled(False)
    if s["actor"] is not None:
        if s["actor"].get_path_name() != s["data"]["actor_path"]:
            raise RuntimeError("Owned actor identity drift")
        if not s["actors"].destroy_actor(s["actor"]):
            raise RuntimeError("Owned actor deletion failed")
        s["actor"] = None
    s["editor"].set_level_viewport_camera_info(*s["camera"])
    s["data"].update(stage_after_cleanup="cleaned", source_after=source_fields(), hashes_after=hashes())
    s["data"]["protected_saved_hashes_unchanged"] = s["data"]["hashes_before"] == s["data"]["hashes_after"]
    record()
    print(json.dumps({"cleaned": True, "receipt": str(s["receipt"]), "hashes_unchanged": s["data"]["protected_saved_hashes_unchanged"], "source_before": s["data"]["source_before"], "source_after": s["data"]["source_after"]}))
