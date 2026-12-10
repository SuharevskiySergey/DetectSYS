"""ALREADY EXECUTED: rim transition material exists; DO NOT REAPPLY.

Created18 nodes, native compiled/saved successfully under integration permission.
Never assigned to a head; host/rig/Blueprint integration remains pending.

Run only under explicit editor creation/compilation/save permission. Existing or
partial destinations refuse reapplication. Compilation is not a pose test.
"""

import hashlib
import json
from pathlib import Path

import unreal


TARGET = "/Game/BeholderPrototype/Materials/M_Lapa5_RimTransition"
RECEIPT = "Saved/Lapa5RimIntegration_cf4c0d8ce3904a5aaeeaa00114fea5d1/TransitionMaterial.json"


def build():
    root = Path(unreal.Paths.project_dir())
    if unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world() is not None:
        raise RuntimeError("Game world exists")
    receipt = root / RECEIPT
    if not receipt.parent.joinpath("Receipt.json").is_file() or receipt.exists():
        raise RuntimeError("Fresh backup required; one installation attempt only")
    if unreal.EditorAssetLibrary.does_asset_exist(TARGET):
        raise RuntimeError("Destination exists; do not reapply")
    shader = (root / "tools/shaders/lapa5_lid_transition_candidate.hlsl").read_text(encoding="utf-8")
    protected = json.loads(receipt.parent.joinpath("Receipt.json").read_text(encoding="utf-8"))["entries"]

    def hashes():
        return {entry["path"]: hashlib.sha256((root / entry["path"]).read_bytes()).hexdigest()
                for entry in protected}

    before = hashes()
    record = dict(target=TARGET, stage="before_creation", assigned=False,
                  shader_sha256=hashlib.sha256(shader.encode("utf-8")).hexdigest(),
                  protected_before=before, tests_run=False, pie_run=False)
    receipt.write_text(json.dumps(record, indent=2), encoding="utf-8")
    library = unreal.MaterialEditingLibrary
    nodes = []
    try:
        material = unreal.AssetToolsHelpers.get_asset_tools().create_asset(
            TARGET.rsplit("/", 1)[1], TARGET.rsplit("/", 1)[0],
            unreal.Material, unreal.MaterialFactoryNew())
        if material is None:
            raise RuntimeError("Material creation failed")
        material.set_editor_property("blend_mode", unreal.BlendMode.BLEND_OPAQUE)
        material.set_editor_property("two_sided", False)
        material.set_editor_property("tangent_space_normal", False)

        def node(cls, x, y):
            result = library.create_material_expression(material, cls, x, y)
            if result is None:
                raise RuntimeError("Expression creation failed")
            nodes.append(result)
            return result

        def connect(source, target, pin, output=""):
            if not library.connect_material_expressions(source, output, target, pin):
                raise RuntimeError("Connection failed: " + pin)

        def single(expression):
            pins = library.get_material_expression_input_names(expression)
            if len(pins) != 1:
                raise RuntimeError("Unexpected single-input expression pins")
            return pins[0]

        def parameter(name, value, y, vector=False):
            cls = unreal.MaterialExpressionVectorParameter if vector else unreal.MaterialExpressionScalarParameter
            result = node(cls, -1700, y)
            result.set_editor_property("parameter_name", name)
            result.set_editor_property("default_value", value)
            return result

        center = parameter("SphereCenterLocal", unreal.LinearColor(0, 0, 0, 0), 200, True)
        inputs = {
            "FrameNormal": parameter("FrameNormal", unreal.LinearColor(0, 0, 1, 0), 400, True),
            "FrameTangent": parameter("FrameTangent", unreal.LinearColor(1, 0, 0, 0), 600, True),
            "PlaneDistance": parameter("PlaneDistance", 27.0, 800),
            "InnerRadius": parameter("InnerRadius", 26.0, 1000),
            "OuterRadius": parameter("OuterRadius", 27.0, 1200),
            "GeometryMode": parameter("GeometryMode", 2.0, 1400),
        }
        position = node(unreal.MaterialExpressionPreSkinnedPosition, -2000, 0)
        centered = node(unreal.MaterialExpressionSubtract, -1400, 0)
        connect(position, centered, "A")
        connect(center, centered, "B")
        uv = node(unreal.MaterialExpressionTextureCoordinate, -1400, 200)
        interpolator = node(unreal.MaterialExpressionVertexInterpolator, -1000, 1900)
        connect(centered, interpolator, single(interpolator))
        for y, source, output, prop in (
                (0, centered, "", unreal.MaterialProperty.MP_WORLD_POSITION_OFFSET),
                (1900, interpolator, "NormalLocal", unreal.MaterialProperty.MP_NORMAL)):
            expression = node(unreal.MaterialExpressionCustom, -500, y)
            expression.set_editor_property("description", "Contact-plane regular/tapered/closed rim")
            expression.set_editor_property("output_type", unreal.CustomMaterialOutputType.CMOT_FLOAT3)
            custom_inputs = []
            for label in ("LocalPosition", "UV", *inputs):
                entry = unreal.CustomInput()
                entry.set_editor_property("input_name", label)
                custom_inputs.append(entry)
            expression.set_editor_property("inputs", custom_inputs)
            outputs = []
            for label, kind in (("NormalLocal", unreal.CustomMaterialOutputType.CMOT_FLOAT3),
                                ("GeometryValid", unreal.CustomMaterialOutputType.CMOT_FLOAT1)):
                entry = unreal.CustomOutput()
                entry.set_editor_property("output_name", label)
                entry.set_editor_property("output_type", kind)
                outputs.append(entry)
            expression.set_editor_property("additional_outputs", outputs)
            expression.set_editor_property("code", shader)
            for label, src in dict(LocalPosition=source, UV=uv, **inputs).items():
                connect(src, expression, label)
            transform = node(unreal.MaterialExpressionTransform, 200, y)
            transform.set_editor_property("transform_source_type", unreal.MaterialVectorCoordTransformSource.TRANSFORMSOURCE_LOCAL)
            transform.set_editor_property("transform_type", unreal.MaterialVectorCoordTransform.TRANSFORM_WORLD)
            connect(expression, transform, single(transform), output)
            result = transform
            if prop == unreal.MaterialProperty.MP_NORMAL:
                result = node(unreal.MaterialExpressionNormalize, 500, y)
                connect(transform, result, single(result))
            if not library.connect_material_property(result, "", prop):
                raise RuntimeError("Material output connection failed")
        tint = parameter("Tint", unreal.LinearColor(0.18, 0.035, 0.055, 1), 2600, True)
        roughness = parameter("Roughness", 0.65, 2800)
        for source, prop in ((tint, unreal.MaterialProperty.MP_BASE_COLOR),
                             (roughness, unreal.MaterialProperty.MP_ROUGHNESS)):
            if not library.connect_material_property(source, "", prop):
                raise RuntimeError("Surface output connection failed")
        record["stage"] = "graph_created_pending_native_compile_save"
    except Exception as error:
        record.update(stage="failed_partial_asset_may_remain", error=str(error))
        raise
    finally:
        after = hashes()
        record.update(nodes=len(nodes), protected_after=after, protected_unchanged=before == after)
        receipt.write_text(json.dumps(record, indent=2), encoding="utf-8")
    if before != after:
        raise RuntimeError("Protected saved assets changed")
    print(json.dumps(record))


if __name__ == "__main__":
    build()
