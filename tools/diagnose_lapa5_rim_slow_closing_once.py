"""ALREADY EXECUTED ONE slowed PIE closing; DO NOT REPLAY without new scope.

Receipt Lapa5SlowClosing_03c7510dd02b4d53a5306614b1bb7a94:18 samples,
11 intermediate (modes0/1),2 tapered. Duration restored; sampled contacts passed.

Reuses ONLY the read-only sample(s) helper of the prior diagnostic, not its
begin/commands/callback. Fresh session and one4second transition; restore the
runtime duration before stopping own PIE. Do not rerun without new permission.
"""

import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import types
import uuid

import unreal

KEY = "_lapa5_slow_close_once"


def write(s):
    (s.folder / "Receipt.json").write_text(json.dumps(s.report, indent=2), encoding="utf-8")


def begin():
    if unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world() is not None or KEY in sys.modules:
        raise RuntimeError("Existing PIE/session")
    root = Path(unreal.Paths.project_dir())
    s = types.ModuleType(KEY)
    spec = importlib.util.spec_from_file_location("_slow_read_helper", root / "tools/diagnose_lapa5_rim_closing_once.py")
    helper = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(helper)
    s.sample = helper.sample
    s.folder = root / "Saved" / ("Lapa5SlowClosing_" + uuid.uuid4().hex)
    s.folder.mkdir()
    s.paths = [root / p for p in (
        "Content/BeholderPrototype/BP_Lapa5_Head.uasset",
        "Content/BeholderPrototype/BP_BeholderLeg_Prototype.uasset",
        "Content/BeholderPrototype/CR_Lapa5_Head.uasset",
        "Content/BeholderPrototype/SKM_Lapa5_Head.uasset",
        "Content/BeholderPrototype/Materials/M_Lapa5_RimTransition.uasset",
        "Content/ThirdPerson/Lvl_ThirdPerson.umap")]
    s.hashes = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in s.paths}
    s.fixture = json.loads((root / "tools/fixtures/lapa5_claw_vertices.json").read_text(encoding="utf-8"))["bones"]
    s.handle = None
    s.report = dict(scope="ONE separately authorized slowed4second closing30/60/90→0/0/0",
                    stage="before_PIE", samples=[], error=None, hashes_before=s.hashes,
                    budgets=dict(contact_cm=.001, endpoint_cm=.001, angle_degrees=.0001),
                    duration_restore_pending=False, pie_stop_pending=True)
    sys.modules[KEY] = s
    write(s)
    print(str(s.folder))


def open_command():
    s = sys.modules[KEY]
    if s.report["stage"] != "before_PIE":
        raise RuntimeError("One open command only")
    w = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world()
    if w is None or "UEDPIE_0_Lvl_ThirdPerson" not in w.get_path_name():
        raise RuntimeError("Wrong PIE world")
    cls = unreal.load_class(None, "/Game/BeholderPrototype/BP_BeholderLeg_Prototype.BP_BeholderLeg_Prototype_C")
    legs = [a for a in unreal.GameplayStatics.get_all_actors_of_class(w, cls) if a.get_actor_label()=="BeholderLeg_Demo"]
    if len(legs)!=1:
        raise RuntimeError("Exact unique leg required")
    s.world, s.leg = w, legs[0]
    s.head = s.leg.get_editor_property("HeadModule").get_editor_property("child_actor")
    if s.head is None or s.head.get_world()!=w:
        raise RuntimeError("Wrong head")
    s.mesh, s.lid = s.head.get_editor_property("HeadMesh"), s.head.get_editor_property("Eyelid")
    for bone in ("Circle_004", "Circle_003", "Circle_005"):
        if s.mesh.get_bone_index(bone)<0:
            raise RuntimeError("Missing bone")
    s.duration = s.head.get_editor_property("ClawTransitionSeconds")
    s.report["original_duration"] = s.duration
    s.leg.call_method("SetHeadNailAngles", (30.0,60.0,90.0))
    s.report["stage"] = "open_command_sent"
    write(s)
    print("ONE30/60/90 command at original duration")


def unbind(s):
    if s.handle is not None:
        unreal.unregister_slate_post_tick_callback(s.handle)
        s.handle = None


def close_and_sample():
    s = sys.modules[KEY]
    if s.report["stage"]!="open_command_sent":
        raise RuntimeError("One close command only")
    initial = s.sample(s)
    if max(abs(a-b) for a,b in zip(initial["angles"],(30,60,90)))>.0001:
        raise RuntimeError("Open pose not reached")
    s.report["initial_sample"] = initial
    s.report["duration_restore_pending"] = True
    write(s)
    s.head.set_editor_property("ClawTransitionSeconds",4.0)
    s.report["runtime_duration_readback"] = s.head.get_editor_property("ClawTransitionSeconds")
    if s.report["runtime_duration_readback"]!=4.0:
        raise RuntimeError("Duration readback mismatch")
    s.start, s.last_time = initial["game_seconds"], None

    def tick(_delta):
        try:
            if unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world()!=s.world:
                raise RuntimeError("World changed")
            now = unreal.GameplayStatics.get_time_seconds(s.world)
            if now==s.last_time:
                return
            s.last_time = now
            row = s.sample(s)
            row["elapsed"] = now-s.start
            s.report["samples"].append(row)
            if now-s.start>=6.0 or len(s.report["samples"])>=1000:
                unbind(s)
                s.report["stage"] = "sampling_complete"
                write(s)
        except Exception as error:
            unbind(s)
            s.report.update(stage="sampling_failed",error=str(error))
            write(s)

    s.callback = tick
    s.handle = unreal.register_slate_post_tick_callback(tick)
    s.report["stage"] = "sampling_closing"
    try:
        s.leg.call_method("SetHeadNailAngles",(0.0,0.0,0.0))
    except Exception:
        unbind(s)
        raise
    write(s)
    print("ONE0/0/0 command, duration4seconds, bounded6game-second callback")


def finish_and_restore():
    s = sys.modules[KEY]
    unbind(s)
    rows = s.report["samples"]
    if rows:
        intermediate = [r for r in rows if any(a>.0001 for a in r["angles"]) and any(a<b-.0001 for a,b in zip(r["angles"],(30,60,90)))]
        final = rows[-1]
        max_plane = max(c["plane_error_cm"] for r in rows for c in r["contacts"])
        max_radius = max(c["radius_error_cm"] for r in rows for c in r["contacts"])
        max_pole = max(c["pole_error_cm"] for c in final["contacts"])
        max_fraction_spread = max(max(a/b for a,b in zip(r["angles"],(30,60,90)))-min(a/b for a,b in zip(r["angles"],(30,60,90))) for r in rows)
        stable = all(r["angles_stable_during_read"] for r in rows)
        summary = dict(samples=len(rows),intermediate_samples=len(intermediate),
            intermediate_modes=sorted(set(r["mode"] for r in intermediate)),
            tapered_samples=sum(r["mode"]==1 for r in rows),
            max_plane_error_cm=max_plane,max_radius_error_cm=max_radius,final_pole_error_cm=max_pole,
            final_angles=final["angles"],final_mode=final["mode"],reads_angle_stable=stable,
            max_shared_fraction_spread=max_fraction_spread,
            passed_sampled_contacts=(s.report["error"] is None and stable and max_plane<=.001 and max_radius<=.001 and max_pole<=.001 and max(abs(a) for a in final["angles"])<=.0001 and final["mode"]==2))
        summary["max_intermediate_time_gap"] = max((b["game_seconds"]-a["game_seconds"] for a,b in zip(intermediate, intermediate[1:])),default=None)
        s.report["summary"] = summary
    else:
        s.report["summary"] = dict(samples=0,passed_sampled_contacts=False)
    if s.report["duration_restore_pending"]:
        s.head.set_editor_property("ClawTransitionSeconds",s.duration)
        s.report["restored_duration_readback"] = s.head.get_editor_property("ClawTransitionSeconds")
        s.report["duration_restored"] = s.report["restored_duration_readback"]==s.duration
        s.report["duration_restore_pending"] = not s.report["duration_restored"]
    write(s)
    print(json.dumps(dict(stage=s.report["stage"],summary=s.report["summary"],duration_restored=s.report.get("duration_restored"),callback_removed=s.handle is None)))


def cleanup_after_stop():
    s = sys.modules[KEY]
    unbind(s)
    if unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world() is not None:
        raise RuntimeError("Stop own PIE first")
    after = {str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in s.paths}
    s.report.update(pie_stop_pending=False,pie_stopped=True,callback_removed=True,session_removed=True,
                    hashes_after=after,saved_hashes_unchanged=after==s.hashes)
    write(s)
    path = str(s.folder/"Receipt.json")
    sys.modules.pop(KEY)
    print(json.dumps(dict(receipt=path,pie_stopped=True,callback_removed=True,session_removed=True,
                         six_hashes_unchanged=after==s.hashes,duration_restored=s.report.get("duration_restored"))))
