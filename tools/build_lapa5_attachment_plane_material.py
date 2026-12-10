"""ALREADY CREATED/COMPILED/SAVED preview material. DO NOT REAPPLY.

Executed once under explicit creation/compile/save scope; 15-node graph.
No assignments,
rig/pose/preview operations, explicit compile or save. Editor graph edits may
themselves schedule shader work. Partial assets are retained on failure.
"""

import hashlib
import json
from pathlib import Path
import uuid

import unreal


TARGET = "/Game/BeholderPrototype/Materials/M_Lapa5_AttachmentPlane_Preview"
PROTECTED = (
    "Content/BeholderPrototype/BP_Lapa5_Head.uasset",
    "Content/BeholderPrototype/CR_Lapa5_Head.uasset",
    "Content/BeholderPrototype/SKM_Lapa5_Head.uasset",
    "Content/BeholderPrototype/SKEL_Lapa5_Head.uasset",
    "Content/BeholderPrototype/SM_Lapa5_EyelidShell.uasset",
    "Content/BeholderPrototype/Materials/M_Lapa5_EyelidGeometry.uasset",
    "Content/BeholderPrototype/Materials/M_EyeLid_Prototype.uasset",
    "Content/BeholderPrototype/Materials/M_Lapa5_EyelidThreePoint_Prototype.uasset",
    "Content/BeholderPrototype/BP_BeholderLeg_Prototype.uasset",
    "Content/ThirdPerson/Lvl_ThirdPerson.umap",
    "tools/shaders/lapa5_lid.hlsl",
)


def build():
    root = Path(unreal.Paths.project_dir()).resolve()
    if unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world() is not None:
        raise RuntimeError("Game world exists; refusing creation")
    name = TARGET.rsplit("/", 1)[1]
    destination = root / ("Content/" + TARGET.removeprefix("/Game/") + ".uasset")
    if (destination.exists() or unreal.EditorAssetLibrary.does_asset_exist(TARGET)
            or unreal.find_object(None, TARGET + "." + name) is not None):
        raise RuntimeError("Destination exists; no overwrite/retry")
    code = (root / "tools/shaders/lapa5_lid_attachment_plane.hlsl").read_text(encoding="utf-8")
    if not code.strip():
        raise RuntimeError("Empty shader")

    def hashes():
        return {p: hashlib.sha256((root / p).read_bytes()).hexdigest()
                if (root / p).is_file() else None for p in PROTECTED}

    before = hashes()
    receipt = root / "Saved" / ("Lapa5AttachmentPlaneMaterial_" + uuid.uuid4().hex + ".json")
    record = dict(target=TARGET, stage="before_creation", protected_before=before,
                  shader_sha256=hashlib.sha256(code.encode("utf-8")).hexdigest(),
                  assigned=False, explicit_compile_save_completed=False)
    with receipt.open("x", encoding="utf-8") as stream:
        json.dump(record, stream, indent=2)
    nodes = []
    library = unreal.MaterialEditingLibrary

    try:
        material = unreal.AssetToolsHelpers.get_asset_tools().create_asset(
            name, TARGET.rsplit("/", 1)[0], unreal.Material, unreal.MaterialFactoryNew())
        if not isinstance(material, unreal.Material):
            raise RuntimeError("Creation failed; no retry")
        record["stage"] = "created_unsaved"
        receipt.write_text(json.dumps(record, indent=2), encoding="utf-8")
        material.set_editor_property("blend_mode", unreal.BlendMode.BLEND_OPAQUE)
        material.set_editor_property("two_sided", False)
        material.set_editor_property("tangent_space_normal", False)

        def node(cls, x, y):
            result = library.create_material_expression(material, cls, x, y)
            if result is None:
                raise RuntimeError("Node creation failed; retain partial graph")
            nodes.append(result)
            return result

        def connect(source, target, pin, output=""):
            if not library.connect_material_expressions(source, output, target, pin):
                raise RuntimeError("Connection failed: " + pin)

        def single(expression):
            pins = library.get_material_expression_input_names(expression)
            if len(pins) != 1:
                raise RuntimeError("Unexpected input pins: " + str(pins))
            return pins[0]

        def parameter(cls, label, value, y):
            result = node(cls, -1600, y)
            result.set_editor_property("parameter_name", label)
            result.set_editor_property("default_value", value)
            return result

        scalar = unreal.MaterialExpressionScalarParameter
        vector = unreal.MaterialExpressionVectorParameter
        center = parameter(vector, "SphereCenterLocal", unreal.LinearColor(0, 0, 0, 0), 200)
        normal = parameter(vector, "PlaneNormal", unreal.LinearColor(0, 0, 1, 0), 400)
        distance = parameter(scalar, "PlaneDistance", 0.0, 600)
        closed = parameter(scalar, "CommandedClosed", 1.0, 800)
        position = node(unreal.MaterialExpressionPreSkinnedPosition, -1900, 0)
        centered = node(unreal.MaterialExpressionSubtract, -1250, 0)
        connect(position, centered, "A")
        connect(center, centered, "B")
        uv = node(unreal.MaterialExpressionTextureCoordinate, -1250, 200)
        interpolator = node(unreal.MaterialExpressionVertexInterpolator, -950, 1100)
        connect(centered, interpolator, single(interpolator))

        def custom(y):
            expression = node(unreal.MaterialExpressionCustom, -600, y)
            expression.set_editor_property("description", "Unverified attachment-plane preview")
            expression.set_editor_property("output_type", unreal.CustomMaterialOutputType.CMOT_FLOAT3)
            inputs = []
            for label in ("LocalPosition", "UV", "PlaneNormal", "PlaneDistance", "CommandedClosed"):
                entry = unreal.CustomInput()
                entry.set_editor_property("input_name", label)
                inputs.append(entry)
            expression.set_editor_property("inputs", inputs)
            extra = unreal.CustomOutput()
            extra.set_editor_property("output_name", "NormalLocal")
            extra.set_editor_property("output_type", unreal.CustomMaterialOutputType.CMOT_FLOAT3)
            expression.set_editor_property("additional_outputs", [extra])
            expression.set_editor_property("code", code)
            return expression

        for y, source, output, prop in (
                (0, centered, "", unreal.MaterialProperty.MP_WORLD_POSITION_OFFSET),
                (1100, interpolator, "NormalLocal", unreal.MaterialProperty.MP_NORMAL)):
            expression = custom(y)
            for src, pin in ((source, "LocalPosition"), (uv, "UV"), (normal, "PlaneNormal"),
                             (distance, "PlaneDistance"), (closed, "CommandedClosed")):
                connect(src, expression, pin)
            transform = node(unreal.MaterialExpressionTransform, 0, y)
            transform.set_editor_property("transform_source_type",
                                          unreal.MaterialVectorCoordTransformSource.TRANSFORMSOURCE_LOCAL)
            transform.set_editor_property("transform_type", unreal.MaterialVectorCoordTransform.TRANSFORM_WORLD)
            connect(expression, transform, single(transform), output)
            result = transform
            if prop == unreal.MaterialProperty.MP_NORMAL:
                result = node(unreal.MaterialExpressionNormalize, 350, y)
                connect(transform, result, single(result))
            if not library.connect_material_property(result, "", prop):
                raise RuntimeError("Output connection failed")

        tint = parameter(vector, "Tint", unreal.LinearColor(0.18, 0.035, 0.055, 1), 1500)
        roughness = parameter(scalar, "Roughness", 0.65, 1750)
        for source, prop in ((tint, unreal.MaterialProperty.MP_BASE_COLOR),
                             (roughness, unreal.MaterialProperty.MP_ROUGHNESS)):
            if not library.connect_material_property(source, "", prop):
                raise RuntimeError("Surface property connection failed")
        record["stage"] = "graph_created_pending_explicit_compile_save"
    except Exception as error:
        record.update(stage="failed_partial_asset_may_remain", error=str(error))
        raise
    finally:
        after = hashes()
        record.update(nodes=len(nodes), protected_after=after,
                      protected_file_hashes_unchanged=(before == after))
        receipt.write_text(json.dumps(record, indent=2), encoding="utf-8")
    if before != after:
        raise RuntimeError("Protected saved files changed; stop without retry")
    print(json.dumps(record))


if __name__ == "__main__":
    build()
