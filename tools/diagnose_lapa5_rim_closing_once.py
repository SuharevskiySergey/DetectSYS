"""ALREADY EXECUTED ONE authorized PIE closing diagnostic; DO NOT REPLAY.

Receipt Lapa5RimClosing_00daf55119f34e8280e1a8e01bc0fa8e:6 samples,
ONLY1 intermediate/mode1 sample. Passed sampled contacts, NOT full trajectory.

Call begin before own PIE, command_open once, arm_closing once; collect from
Slate post-tick without extra rig updates. Always remove callback in cleanup.
Never replay without fresh permission. Does not start/stop PIE or save assets.
"""

import hashlib
import json
import math
from pathlib import Path
import sys
import types
import uuid

import unreal

KEY = "_lapa5_rim_closing_once"


def write(s):
    (s.folder / "Receipt.json").write_text(json.dumps(s.report, indent=2), encoding="utf-8")


def begin():
    editor = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)
    if editor.get_game_world() is not None or KEY in sys.modules:
        raise RuntimeError("Existing PIE/session; no launch")
    for name in ("register_slate_post_tick_callback", "unregister_slate_post_tick_callback"):
        if not hasattr(unreal, name):
            raise RuntimeError("Missing callback binding: " + name)
    root = Path(unreal.Paths.project_dir())
    s = types.ModuleType(KEY)
    s.folder = root / "Saved" / ("Lapa5RimClosing_" + uuid.uuid4().hex)
    s.folder.mkdir()
    s.paths = [root / p for p in (
        "Content/BeholderPrototype/BP_Lapa5_Head.uasset",
        "Content/BeholderPrototype/BP_BeholderLeg_Prototype.uasset",
        "Content/BeholderPrototype/CR_Lapa5_Head.uasset",
        "Content/BeholderPrototype/SKM_Lapa5_Head.uasset",
        "Content/BeholderPrototype/Materials/M_Lapa5_RimTransition.uasset",
        "Content/ThirdPerson/Lvl_ThirdPerson.umap",
    )]
    s.hashes = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in s.paths}
    s.fixture = json.loads((root / "tools/fixtures/lapa5_claw_vertices.json").read_text(encoding="utf-8"))["bones"]
    s.handle = None
    s.report = dict(scope="ONE authorized PIE closing transition30/60/90 to0/0/0",
                    hashes_before=s.hashes, samples=[], callback_error=None,
                    budgets=dict(contact_cm=.001, endpoint_cm=.001, angle_degrees=.0001),
                    stage="before_PIE", pie_stop_pending=True,
                    limitations=["Historical fixture contacts via actual bone getters; not fresh skin/GPU rim",
                                 "Slate post-tick samples, not every hidden engine substep or continuous proof"])
    sys.modules[KEY] = s
    write(s)
    print(str(s.folder))


def command_open():
    s = sys.modules[KEY]
    if s.report["stage"] != "before_PIE":
        raise RuntimeError("One open command only")
    w = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world()
    if w is None or "UEDPIE_0_Lvl_ThirdPerson" not in w.get_path_name():
        raise RuntimeError("Wrong PIE world")
    cls = unreal.load_class(None, "/Game/BeholderPrototype/BP_BeholderLeg_Prototype.BP_BeholderLeg_Prototype_C")
    legs = [a for a in unreal.GameplayStatics.get_all_actors_of_class(w, cls)
            if a.get_actor_label() == "BeholderLeg_Demo"]
    if len(legs) != 1:
        raise RuntimeError("Exact unique leg required")
    s.world, s.leg = w, legs[0]
    s.head = s.leg.get_editor_property("HeadModule").get_editor_property("child_actor")
    if s.head is None or s.head.get_world() != w:
        raise RuntimeError("Wrong head")
    s.mesh, s.lid = s.head.get_editor_property("HeadMesh"), s.head.get_editor_property("Eyelid")
    for bone in ("Circle_004", "Circle_003", "Circle_005"):
        if s.mesh.get_bone_index(bone) < 0:
            raise RuntimeError("Missing bone: " + bone)
    s.leg.call_method("SetHeadNailAngles", (30.0, 60.0, 90.0))
    s.report["stage"] = "open_command_sent"
    write(s)
    print("ONE open command30/60/90 sent")


def sample(s):
    angles_before = [s.head.get_editor_property("nail_" + str(i)) for i in (1, 2, 3)]
    material = s.lid.get_material(0)
    if not isinstance(material, unreal.MaterialInstanceDynamic):
        raise RuntimeError("Expected current MID")
    parent = material.get_editor_property("parent")
    if parent is None or parent.get_path_name() != "/Game/BeholderPrototype/Materials/M_Lapa5_RimTransition.M_Lapa5_RimTransition":
        raise RuntimeError("Unexpected material parent")
    scalar = {n: material.get_scalar_parameter_value(n) for n in ("PlaneDistance", "GeometryMode")}

    def color(name):
        c = material.get_vector_parameter_value(name)
        return (c.r, c.g, c.b)

    center, normal = color("SphereCenterLocal"), color("FrameNormal")
    pole = (center[0], center[1], center[2] + 27)
    transform = s.lid.get_world_transform()
    contacts = []
    for bone, index in zip(("Circle_004", "Circle_003", "Circle_005"), (2, 0, 3)):
        bone_world = s.mesh.get_bone_transform(bone, unreal.RelativeTransformSpace.RTS_WORLD)
        point = transform.inverse_transform_location(bone_world.transform_location(unreal.Vector(*s.fixture[bone][index])))
        p = (point.x, point.y, point.z)
        relative = tuple(a - b for a, b in zip(p, center))
        contacts.append(dict(bone=bone, point_lid=p,
                             radius_error_cm=abs(math.hypot(*relative) - 27),
                             plane_error_cm=abs(math.fsum(a*b for a, b in zip(normal, relative)) - scalar["PlaneDistance"]),
                             pole_error_cm=math.dist(p, pole)))
    angles_after = [s.head.get_editor_property("nail_" + str(i)) for i in (1, 2, 3)]
    return dict(game_seconds=unreal.GameplayStatics.get_time_seconds(s.world),
                angles=angles_before, angles_stable_during_read=angles_before == angles_after,
                distance=scalar["PlaneDistance"], mode=scalar["GeometryMode"],
                normal=normal, contacts=contacts)


def unbind(s):
    if s.handle is not None:
        unreal.unregister_slate_post_tick_callback(s.handle)
        s.handle = None


def arm_closing():
    s = sys.modules[KEY]
    if s.report["stage"] != "open_command_sent":
        raise RuntimeError("One closing command only")
    initial = sample(s)
    if max(abs(a - b) for a, b in zip(initial["angles"], (30, 60, 90))) > .0001:
        raise RuntimeError("Open pose not reached; no close command")
    s.report["initial_sample"] = initial
    s.start = initial["game_seconds"]
    s.last_time = None

    def tick(_delta):
        try:
            current_world = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world()
            if current_world != s.world:
                raise RuntimeError("PIE world changed")
            now = unreal.GameplayStatics.get_time_seconds(s.world)
            if now == s.last_time:
                return
            s.last_time = now
            row = sample(s)
            row["elapsed"] = now - s.start
            s.report["samples"].append(row)
            if now - s.start >= 2.0 or len(s.report["samples"]) >= 600:
                unbind(s)
                s.report["stage"] = "sampling_complete"
                write(s)
        except Exception as error:
            unbind(s)
            s.report.update(stage="sampling_failed", callback_error=str(error))
            write(s)

    s.callback = tick
    s.handle = unreal.register_slate_post_tick_callback(tick)
    try:
        s.report["stage"] = "sampling_closing"
        s.leg.call_method("SetHeadNailAngles", (0.0, 0.0, 0.0))
    except Exception:
        unbind(s)
        raise
    write(s)
    print("ONE closing command0/0/0 sent; bounded2game-second Slate post-tick sampling")


def finish_read():
    s = sys.modules[KEY]
    # Read-only completion: do not extend/restart the diagnostic sampling window.
    if s.handle is not None:
        unbind(s)
        s.report["stage"] = "sampling_stopped_at_completion_read"
    rows = s.report["samples"]
    if not rows:
        s.report["summary"] = dict(outcome="no_samples", passed=False)
    else:
        max_plane = max(c["plane_error_cm"] for r in rows for c in r["contacts"])
        max_radius = max(c["radius_error_cm"] for r in rows for c in r["contacts"])
        intermediate = [r for r in rows if any(a > .0001 for a in r["angles"]) and any(a < b-.0001 for a,b in zip(r["angles"],(30,60,90)))]
        final = rows[-1]
        closed = max(abs(a) for a in final["angles"]) <= .0001 and final["mode"] == 2
        pole_error = max(c["pole_error_cm"] for c in final["contacts"])
        stable = all(r["angles_stable_during_read"] for r in rows)
        ratios = max((max(a/b for a,b in zip(r["angles"], (30,60,90))) - min(a/b for a,b in zip(r["angles"], (30,60,90))) for r in rows), default=0)
        s.report["summary"] = dict(samples=len(rows), intermediate_samples=len(intermediate),
            tapered_samples=sum(r["mode"] == 1 for r in rows), modes=sorted(set(r["mode"] for r in rows)),
            max_plane_error_cm=max_plane, max_radius_error_cm=max_radius,
            final_angles=final["angles"], final_mode=final["mode"], final_pole_error_cm=pole_error,
            reads_angle_stable=stable, max_shared_fraction_spread=ratios,
            passed_sampled_contacts=(s.report["callback_error"] is None and max_plane<=.001 and max_radius<=.001 and closed and pole_error<=.001 and stable),
            note="Coverage counts must be considered; no continuous/all-frames guarantee")
    write(s)
    print(json.dumps(dict(stage=s.report["stage"], summary=s.report["summary"], callback_removed=s.handle is None)))


def cleanup_after_stop():
    s = sys.modules[KEY]
    unbind(s)
    if unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world() is not None:
        raise RuntimeError("Own PIE must be stopped first")
    after = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in s.paths}
    s.report.update(pie_stop_pending=False, pie_stopped=True, callback_removed=s.handle is None,
                    hashes_after=after, saved_hashes_unchanged=after==s.hashes, session_removed=True)
    write(s)
    path = str(s.folder / "Receipt.json")
    sys.modules.pop(KEY)
    print(json.dumps(dict(receipt=path, pie_stopped=True, callback_removed=True,
                         six_hashes_unchanged=after==s.hashes, session_removed=KEY not in sys.modules)))
