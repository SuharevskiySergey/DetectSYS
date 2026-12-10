"""One-time new-only dense shell import and scoped A/B preview; needs consent.

No installed mesh/material/rig replacement, level save, PIE or animation.
Explicit entrypoints only; no automatic retry/overwrite/cleanup of other actors.
"""

import hashlib
import importlib.util
import json
from pathlib import Path
import uuid

import unreal


TARGET = "/Game/BeholderPrototype/SM_Lapa5_EyelidShell_256Preview"
MATERIAL = "/Game/BeholderPrototype/Materials/M_Lapa5_EyelidThreePoint_Prototype"
_preview = None


def _module(path, name):
    spec = importlib.util.spec_from_file_location(name, str(path))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def create_mesh():
    root = Path(unreal.Paths.project_dir()).resolve()
    if unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world() is not None:
        raise RuntimeError("No import during PIE")
    destination = root / "Content/BeholderPrototype/SM_Lapa5_EyelidShell_256Preview.uasset"
    if (destination.exists() or unreal.EditorAssetLibrary.does_asset_exist(TARGET)
            or unreal.find_object(None, TARGET + "." + TARGET.rsplit("/", 1)[1]) is not None):
        raise RuntimeError("Dense preview mesh exists; refusing overwrite/retry")
    parent = unreal.load_asset(MATERIAL)
    if not isinstance(parent, unreal.Material):
        raise RuntimeError("Existing compiled prototype material required")
    protected = [root / name for name in (
        "Content/BeholderPrototype/SM_Lapa5_EyelidShell.uasset",
        "Content/BeholderPrototype/Materials/M_Lapa5_EyelidGeometry.uasset",
        "Content/BeholderPrototype/Materials/M_Lapa5_EyelidThreePoint_Prototype.uasset",
        "Content/BeholderPrototype/BP_Lapa5_Head.uasset",
        "Content/BeholderPrototype/CR_Lapa5_Head.uasset",
        "Content/BeholderPrototype/SKM_Lapa5_Head.uasset",
        "Content/BeholderPrototype/SKEL_Lapa5_Head.uasset",
        "Content/BeholderPrototype/BP_BeholderLeg_Prototype.uasset",
        "Content/ThirdPerson/Lvl_ThirdPerson.umap",
    )]
    before = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in protected}
    run = uuid.uuid4().hex
    receipt = root / "Saved" / ("Lapa5DenseShellImport_" + run + ".json")
    record = {"target": TARGET, "stage": "before_import", "protected_before": before,
              "longitudes": 256, "latitudes": 24}
    with receipt.open("x", encoding="utf-8") as stream:
        json.dump(record, stream, indent=2)
    generator = _module(root / "tools/generate_lapa5_lid.py", "lapa5_dense_generator")
    vertices, normals, uvs, triangles = generator.build_lid(256, 24)
    lines = ["# Lapa5 256-longitude preview shell; local cm", "o Lapa5DensePreview"]
    lines += ["v " + " ".join(f"{v:.10f}" for v in row) for row in vertices]
    lines += ["vt " + " ".join(f"{v:.10f}" for v in row) for row in uvs]
    lines += ["vn " + " ".join(f"{v:.10f}" for v in row) for row in normals]
    lines += ["f " + " ".join(f"{i}/{i}/{i}" for i in face) for face in triangles]
    obj = root / "Saved" / ("Lapa5DenseShell_" + run + ".obj")
    with obj.open("x", encoding="utf-8") as stream:
        stream.write("\n".join(lines) + "\n")
    options = unreal.FbxImportUI()
    options.automated_import_should_detect_type = False
    options.import_mesh = True
    options.import_as_skeletal = False
    options.mesh_type_to_import = unreal.FBXImportType.FBXIT_STATIC_MESH
    options.import_materials = False
    options.import_textures = False
    data = options.static_mesh_import_data
    data.auto_generate_collision = False
    data.convert_scene = False
    data.convert_scene_unit = False
    data.generate_lightmap_u_vs = False
    task = unreal.AssetImportTask()
    task.filename = str(obj)
    task.destination_path = TARGET.rsplit("/", 1)[0]
    task.destination_name = TARGET.rsplit("/", 1)[1]
    task.automated = True
    task.replace_existing = False
    task.save = False
    task.factory = unreal.FbxFactory()
    task.options = options
    unreal.AssetToolsHelpers.get_asset_tools().import_asset_tasks([task])
    mesh = unreal.load_asset(TARGET)
    if not isinstance(mesh, unreal.StaticMesh):
        raise RuntimeError("Import failed; no retry")
    record.update(stage="imported_pending_save", imported_paths=list(task.imported_object_paths))
    receipt.write_text(json.dumps(record, indent=2), encoding="utf-8")
    mesh.set_material(0, parent)  # NEW mesh slot only, no parent material mutation.
    nanite = mesh.get_editor_property("nanite_settings")
    nanite.set_editor_property("enabled", False)
    mesh.set_editor_property("nanite_settings", nanite)
    if not unreal.EditorAssetLibrary.save_loaded_asset(mesh):
        raise RuntimeError("New mesh save failed; no retry")
    after = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in protected}
    record.update(stage="saved", vertices=len(vertices), source_triangles=len(triangles),
                  protected_after=after, protected_files_unchanged=(before == after),
                  mesh_sha256=hashlib.sha256(destination.read_bytes()).hexdigest())
    receipt.write_text(json.dumps(record, indent=2), encoding="utf-8")
    if before != after:
        raise RuntimeError("Protected files changed; stop without reverting others' work")
    print(json.dumps({"target": TARGET, "receipt": str(receipt),
                      "vertices": len(vertices), "source_triangles": len(triangles),
                      "saved": True, "protected_files_unchanged": True}))


def begin_preview():
    global _preview
    if _preview is not None:
        raise RuntimeError("A/B preview already prepared")
    root = Path(unreal.Paths.project_dir()).resolve()
    dense = unreal.load_asset(TARGET)
    if not isinstance(dense, unreal.StaticMesh):
        raise RuntimeError("Dense mesh must already exist")
    _preview = _module(root / "tools/preview_lapa5_three_point_material.py", "lapa5_ab_preview_owned")
    _preview.begin()
    state = _preview._state
    dense_file = root / "Content/BeholderPrototype/SM_Lapa5_EyelidShell_256Preview.uasset"
    state["protected"].append(dense_file)
    state["data"]["protected_before"][str(dense_file)] = hashlib.sha256(dense_file.read_bytes()).hexdigest()
    state["data"]["ab_meshes"] = {"64": _preview.MESH, "256": TARGET}
    state["data"]["ab_switches"] = []
    _preview.pose("asymmetric")
    print(json.dumps({"ab_preview_ready": True, "anchors": [0.2, 1.0, 0.6],
                      "receipt": str(state["receipt"])}))


def switch_mesh(resolution):
    if _preview is None or _preview._state["actor"] is None:
        raise RuntimeError("No owned A/B preview actor")
    state = _preview._state
    if state["editor"].get_game_world() is not None:
        raise RuntimeError("No A/B change during PIE")
    path = state["data"]["ab_meshes"][str(resolution)]
    mesh = unreal.load_asset(path)
    if not isinstance(mesh, unreal.StaticMesh):
        raise RuntimeError("Existing comparison mesh required")
    component = state["actor"].static_mesh_component
    component.set_static_mesh(mesh)
    component.set_material(0, state["mid"])  # Exact SAME transient MID for both meshes.
    state["data"]["ab_switches"].append({"resolution": resolution, "mesh": path,
                                          "mid_path": state["mid"].get_path_name()})
    _preview._record()
    print(json.dumps({"resolution": resolution, "actor": state["actor"].get_path_name(),
                      "mid": state["mid"].get_path_name()}))


def cleanup():
    if _preview is None:
        raise RuntimeError("No owned preview; no actor search/delete fallback")
    _preview.cleanup()
