"""ALREADY APPLIED and native compiled/saved; DO NOT REAPPLY.

Normal-only correction installed 2026-12-05; no new visual/PIE verification.

Does not rebuild the installed graph or touch the WPO Custom node. No tests,
PIE, instance assignments, geometry changes or gameplay function calls.
"""

import hashlib
import json
from pathlib import Path

import unreal


def apply():
    root = Path(unreal.Paths.project_dir())
    folder = root / "Saved/Lapa5RimNormalFix_20261205_0664e33583d94225be66115b9039fcd6"
    receipt = folder / "Receipt.json"
    record = json.loads(receipt.read_text(encoding="utf-8"))
    if record["stage"] != "backup_before_normal_only_fix":
        raise RuntimeError("This correction was already attempted")
    if unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world() is not None:
        raise RuntimeError("PIE active")
    material_path = "/Game/BeholderPrototype/Materials/M_Lapa5_RimTransition"
    material = unreal.load_asset(material_path)
    vertex = unreal.find_object(material, "MaterialExpressionCustom_0")
    pixel = unreal.find_object(material, "MaterialExpressionCustom_1")
    if not isinstance(vertex, unreal.MaterialExpressionCustom) or not isinstance(pixel, unreal.MaterialExpressionCustom):
        raise RuntimeError("Exact existing Custom nodes not found")
    old_vertex = vertex.get_editor_property("code")
    old_pixel = pixel.get_editor_property("code")
    original = (folder / "tools/shaders/lapa5_lid_transition_candidate.hlsl").read_text(encoding="utf-8")
    if old_vertex != original or old_pixel != original:
        raise RuntimeError("Material changed since inspected baseline")
    inputs = [str(v.get_editor_property("input_name")) for v in pixel.get_editor_property("inputs")]
    if inputs != ["LocalPosition", "UV", "FrameNormal", "FrameTangent", "PlaneDistance",
                  "InnerRadius", "OuterRadius", "GeometryMode"]:
        raise RuntimeError("Unexpected pixel Custom contract")
    shader = (root / "tools/shaders/lapa5_lid_transition_normal.hlsl").read_text(encoding="utf-8")
    if not shader.startswith("// PIXEL NORMAL ONLY."):
        raise RuntimeError("Unexpected replacement source")
    protected = ["Content/BeholderPrototype/BP_Lapa5_Head.uasset",
                 "Content/BeholderPrototype/BP_BeholderLeg_Prototype.uasset",
                 "Content/BeholderPrototype/CR_Lapa5_Head.uasset",
                 "Content/BeholderPrototype/SKM_Lapa5_Head.uasset",
                 "Content/BeholderPrototype/SM_Lapa5_EyelidShell.uasset",
                 "Content/ThirdPerson/Lvl_ThirdPerson.umap",
                 "tools/shaders/lapa5_lid_transition_candidate.hlsl"]
    record.update(stage="normal_edit_attempt_started", protected_before={
        p: hashlib.sha256((root / p).read_bytes()).hexdigest() for p in protected})
    receipt.write_text(json.dumps(record, indent=2), encoding="utf-8")
    pixel.set_editor_property("code", shader)
    pixel.set_editor_property("description", "Pixel analytic normal; no vertex-radius admission")
    if vertex.get_editor_property("code") != old_vertex or pixel.get_editor_property("code") != shader:
        raise RuntimeError("Custom source readback mismatch")
    record.update(stage="normal_source_changed_pending_native_compile_save",
                  wpo_source_unchanged=True,
                  wpo_sha256=hashlib.sha256(old_vertex.encode("utf-8")).hexdigest(),
                  pixel_sha256=hashlib.sha256(shader.encode("utf-8")).hexdigest(),
                  tests_run=False, pie_run=False, geometry_changed=False)
    receipt.write_text(json.dumps(record, indent=2), encoding="utf-8")
    print(json.dumps(record))


if __name__ == "__main__":
    apply()
