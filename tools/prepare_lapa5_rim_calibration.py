"""ALREADY EXECUTED authoring preparation; the three rig pin edits are installed.

Do not rerun or apply the saved plan again. No rig solve or pose test was run.

Existing fixture indices are explicit calibration landmarks, not fresh export.
The resulting pin edits translate the whole claw and retain the sphere pivot.
"""

import hashlib
import json
from pathlib import Path
import re

import unreal


def prepare():
    root = Path(unreal.Paths.project_dir())
    folder = root / "Saved/Lapa5RimIntegration_cf4c0d8ce3904a5aaeeaa00114fea5d1"
    destination = folder / "RigCalibrationPlan.json"
    if destination.exists():
        raise RuntimeError("Authoring plan exists; no reapplication")
    if unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world() is not None:
        raise RuntimeError("PIE active")
    legs = [a for a in unreal.get_editor_subsystem(unreal.EditorActorSubsystem).get_all_level_actors()
            if a.get_actor_label() == "BeholderLeg_Demo"]
    if len(legs) != 1:
        raise RuntimeError("Exact unique leg required")
    head = legs[0].get_editor_property("HeadModule").get_editor_property("child_actor")
    mesh = head.get_editor_property("HeadMesh").get_world_transform()
    lid = head.get_editor_property("Eyelid").get_world_transform()
    if abs(abs(sum(getattr(mesh.rotation, k) * getattr(lid.rotation, k)
                   for k in ("x", "y", "z", "w"))) - 1) > 1e-8:
        raise RuntimeError("Different mesh/lid rotations")
    ratios = [getattr(mesh.scale3d, k) / getattr(lid.scale3d, k) for k in ("x", "y", "z")]
    if max(abs(v - .25) for v in ratios) > 1e-8:
        raise RuntimeError("Changed or nonuniform mesh/lid frame")
    asset = unreal.load_asset("/Game/BeholderPrototype/CR_Lapa5_Head")
    model = asset.get_model()

    def initial(bone):
        return asset.hierarchy.get_global_transform(
            unreal.RigElementKey(name=bone, type=unreal.RigElementType.BONE), initial=True)

    def xyz(v):
        return [v.x, v.y, v.z]

    def vector_text(v):
        return "(X=" + repr(v.x) + ",Y=" + repr(v.y) + ",Z=" + repr(v.z) + ")"

    def parse(text):
        values = {k: float(v) for k, v in re.findall(r"([XYZ])=([-+\d.eE]+)", text)}
        if set(values) != {"X", "Y", "Z"}:
            raise RuntimeError("Unrecognized vector serialization")
        return unreal.Vector(values["X"], values["Y"], values["Z"])

    center = lid.inverse_transform_location(mesh.transform_location(initial("Sphere").translation))
    pole = center + unreal.Vector(0, 0, 27)
    fixture_path = root / "tools/fixtures/lapa5_claw_vertices.json"
    fixture = json.loads(fixture_path.read_text(encoding="utf-8"))
    rows, steps = [], []
    for i, (bone, index) in enumerate(zip(("Circle_004", "Circle_003", "Circle_005"), (2, 0, 3))):
        transform = initial(bone)
        contact = unreal.Vector(*fixture["bones"][bone][index])
        goal_model = mesh.inverse_transform_location(lid.transform_location(pole))
        delta = transform.inverse_transform_location(goal_model) - contact
        pivot = model.find_pin("PivotOffset" + str(i) + ".A")
        rotated = model.find_pin("RotatedPivot" + str(i) + ".Vector")
        if (pivot.get_linked_source_pins() or rotated.get_linked_source_pins()
                or pivot.get_default_value() != rotated.get_default_value()):
            raise RuntimeError("Old pivot graph does not match authoring assumptions")
        old = rotated.get_default_value()
        new = vector_text(parse(old) - delta)
        steps.append(dict(edit="set_pin", pin="RotatedPivot" + str(i) + ".Vector", value=new))
        axis_pin = model.find_pin("Rotation" + str(i) + ".Axis")
        if axis_pin.get_linked_source_pins():
            raise RuntimeError("Axis dynamically driven")
        axis = transform.rotation.rotate_vector(parse(axis_pin.get_default_value()))
        rows.append(dict(bone=bone, fixture_index=index, delta_bone_local=xyz(delta),
                         old_rotated_pivot=old, new_rotated_pivot=new, axis_lid=xyz(axis),
                         initial_contact_lid=xyz(lid.inverse_transform_location(
                             mesh.transform_location(transform.transform_location(contact))))))
    record = dict(status="authoring_plan_not_applied", sphere_center_lid=xyz(center),
                  pole_lid=xyz(pole), radius=27,
                  fixture_sha256=hashlib.sha256(fixture_path.read_bytes()).hexdigest(),
                  landmarks="Existing fixture indices; no fresh export/art acceptance",
                  rows=rows, tool_params=dict(assetPath="/Game/BeholderPrototype/CR_Lapa5_Head",
                                             steps=steps, save=True))
    destination.write_text(json.dumps(record, indent=2), encoding="utf-8")
    print(json.dumps(record))


if __name__ == "__main__":
    prepare()
