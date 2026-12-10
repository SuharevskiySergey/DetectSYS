"""Scoped editor-only temporary shell preview; explicit user permission required.

One separately authorized four-pose session completed and cleaned up; see
docs/Lapa5ThreePointVisualPreview.md. Further sessions need new permission.

No asset writes, compile, PIE or animation. begin/pose/cleanup are explicit;
cleanup destroys only the exact actor reference created by this module.
"""

import hashlib
import json
from pathlib import Path
import uuid

import unreal


MATERIAL = "/Game/BeholderPrototype/Materials/M_Lapa5_EyelidThreePoint_Prototype"
MESH = "/Game/BeholderPrototype/SM_Lapa5_EyelidShell"
POSES = {
    "open": (1.0, 1.0, 1.0),
    "half": (0.5, 0.5, 0.5),
    "asymmetric": (0.2, 1.0, 0.6),
    "closed": (0.0, 0.0, 0.0),
}
_state = None


def _hashes(paths):
    return {str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in paths}


def _record():
    state = _state
    state["receipt"].write_text(json.dumps(state["data"], indent=2), encoding="utf-8")


def begin():
    global _state
    if _state is not None:
        raise RuntimeError("A preview state already exists; do not create another")
    editor = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)
    actors = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
    if editor.get_game_world() is not None:
        raise RuntimeError("No preview during PIE/game world")
    mesh = unreal.load_asset(MESH)
    material = unreal.load_asset(MATERIAL)
    if not isinstance(mesh, unreal.StaticMesh) or not isinstance(material, unreal.Material):
        raise RuntimeError("Existing shell mesh and compiled material required")
    root = Path(unreal.Paths.project_dir()).resolve()
    protected = [root / name for name in (
        "Content/BeholderPrototype/Materials/M_Lapa5_EyelidThreePoint_Prototype.uasset",
        "Content/BeholderPrototype/SM_Lapa5_EyelidShell.uasset",
        "Content/BeholderPrototype/Materials/M_Lapa5_EyelidGeometry.uasset",
        "Content/BeholderPrototype/BP_Lapa5_Head.uasset",
        "Content/BeholderPrototype/CR_Lapa5_Head.uasset",
        "Content/BeholderPrototype/SKM_Lapa5_Head.uasset",
        "Content/BeholderPrototype/SKEL_Lapa5_Head.uasset",
        "Content/BeholderPrototype/BP_BeholderLeg_Prototype.uasset",
        "Content/ThirdPerson/Lvl_ThirdPerson.umap",
    )]
    before = _hashes(protected)
    camera = editor.get_level_viewport_camera_info()
    if not camera or len(camera) != 2:
        raise RuntimeError("Viewport camera required before creating preview")
    run = uuid.uuid4().hex
    _state = {"actor": None, "mid": None, "editor": editor, "actors": actors,
              "camera": camera, "protected": protected,
              "receipt": root / "Saved" / ("Lapa5ThreePointPreview_" + run + ".json"),
              "data": {"run": run, "stage": "before_spawn", "material": MATERIAL,
                       "mesh": MESH, "protected_before": before, "poses": [],
                       "saved_level": False, "asset_assignments": False}}
    _record()
    # Far above existing content, intentionally floating, no collision/gameplay.
    actor = actors.spawn_actor_from_class(unreal.StaticMeshActor,
                                         unreal.Vector(0, 0, 4000), unreal.Rotator(), True)
    if actor is None:
        raise RuntimeError("Preview spawn failed; state retained, no automatic retry")
    _state["actor"] = actor
    _state["data"].update(actor_path=actor.get_path_name(), stage="actor_created")
    _record()
    actor.set_actor_label("Lapa5ThreePointPreview_" + run)
    actor.set_editor_property("tags", [unreal.Name("mcp.placement.ok"), unreal.Name(run)])
    actor.set_actor_scale3d(unreal.Vector(3, 3, 3))
    component = actor.static_mesh_component
    component.set_static_mesh(mesh)
    component.set_collision_enabled(unreal.CollisionEnabled.NO_COLLISION)
    component.set_editor_property("bounds_scale", 2.0)  # Preview component only.
    mid = component.create_dynamic_material_instance(0, material)
    if not isinstance(mid, unreal.MaterialInstanceDynamic):
        raise RuntimeError("Dynamic material creation failed; cleanup required")
    _state["mid"] = mid
    _state["data"].update(mid_path=mid.get_path_name(), stage="preview_ready")
    _record()
    print(json.dumps({"actor": actor.get_path_name(), "mid": mid.get_path_name(),
                      "receipt": str(_state["receipt"]), "location": [0, 0, 4000],
                      "camera_recommended": [0, -180, 4460], "rotation_recommended": [-68.63, 90, 0]}))


def pose(name):
    if _state is None or _state["actor"] is None or _state["mid"] is None:
        raise RuntimeError("No prepared preview")
    if _state["editor"].get_game_world() is not None:
        raise RuntimeError("No preview during PIE")
    values = POSES[name]
    mid = _state["mid"]
    mid.set_vector_parameter_value("AnchorOpening", unreal.LinearColor(*values, 1.0))
    mid.set_scalar_parameter_value("PhaseRadians", 0.0)
    mid.set_scalar_parameter_value("MaxApertureRadians", 1.0)
    _state["data"]["poses"].append({"name": name, "anchors": values})
    _record()
    print(json.dumps({"pose": name, "anchors": values, "actor": _state["actor"].get_path_name()}))


def cleanup():
    if _state is None:
        raise RuntimeError("No owned preview state; no actor search/delete fallback")
    actor = _state["actor"]
    if actor is not None:
        if actor.get_path_name() != _state["data"]["actor_path"]:
            raise RuntimeError("Owned actor identity drift; refusing deletion")
        if not _state["actors"].destroy_actor(actor):
            raise RuntimeError("Owned preview cleanup failed")
        _state["actor"] = None
    _state["mid"] = None
    _state["editor"].set_level_viewport_camera_info(*_state["camera"])
    after = _hashes(_state["protected"])
    unchanged = after == _state["data"]["protected_before"]
    _state["data"].update(stage="cleaned", destroyed_owned_actor=True,
                          protected_after=after, protected_files_unchanged=unchanged,
                          camera_restored=True)
    _record()
    print(json.dumps({"cleaned": True, "protected_files_unchanged": unchanged,
                      "receipt": str(_state["receipt"])}))
    if not unchanged:
        raise RuntimeError("Protected files changed; report, do not revert others' work")
