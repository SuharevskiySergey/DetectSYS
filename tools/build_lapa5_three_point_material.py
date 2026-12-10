"""One-time isolated material graph creation; editor Python, explicit consent only.

ALREADY CREATED/COMPILED/SAVED under separate authorization. Do not reapply.
The subsystem guard API replacement after creation has not been rerun/tested.

Refuses an existing destination (including loaded unsaved assets). Never assigns
the material, edits a mesh/Blueprint/rig or runs PIE. A separate scoped native
compile/save call must verify completion; do not treat this script as a test.
"""

import hashlib
import json
from pathlib import Path
import uuid

import unreal


TARGET = "/Game/BeholderPrototype/Materials/M_Lapa5_EyelidThreePoint_Prototype"


def build():
    root = Path(unreal.Paths.project_dir()).resolve()
    if unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world() is not None:
        raise RuntimeError("Refusing material creation while a game world exists")
    destination = root / "Content/BeholderPrototype/Materials/M_Lapa5_EyelidThreePoint_Prototype.uasset"
    if (unreal.EditorAssetLibrary.does_asset_exist(TARGET) or destination.exists()
            or unreal.find_object(None, TARGET + "." + TARGET.rsplit("/", 1)[1]) is not None):
        raise RuntimeError("Destination already exists; no overwrite or automatic retry")
    shader = root / "tools/shaders/lapa5_lid_three_point.hlsl"
    code = shader.read_text(encoding="utf-8")
    if not code.strip():
        raise RuntimeError("Shader source is empty")

    # Byte observations only: do not load, compile or save these old assets.
    protected = [
        "Content/BeholderPrototype/BP_Lapa5_Head.uasset",
        "Content/BeholderPrototype/CR_Lapa5_Head.uasset",
        "Content/BeholderPrototype/SKM_Lapa5_Head.uasset",
        "Content/BeholderPrototype/SKEL_Lapa5_Head.uasset",
        "Content/BeholderPrototype/SM_Lapa5_EyelidShell.uasset",
        "Content/BeholderPrototype/Materials/M_Lapa5_EyelidGeometry.uasset",
        "Content/BeholderPrototype/BP_BeholderLeg_Prototype.uasset",
        "tools/shaders/lapa5_lid.hlsl",
        "tools/build_lapa5_lid_asset.py",
    ]

    def hashes():
        return {name: hashlib.sha256((root / name).read_bytes()).hexdigest()
                if (root / name).is_file() else None for name in protected}

    before = hashes()
    receipt = root / "Saved" / ("Lapa5ThreePointMaterialGraph_" + uuid.uuid4().hex + ".json")
    record = {"target": TARGET, "stage": "before_creation", "shader_sha256":
              hashlib.sha256(code.encode("utf-8")).hexdigest(), "protected_before": before,
              "assigned": False, "explicit_compile_save_completed": False}
    with receipt.open("x", encoding="utf-8") as stream:
        json.dump(record, stream, indent=2)

    library = unreal.MaterialEditingLibrary
    name = TARGET.rsplit("/", 1)[1]
    material = unreal.AssetToolsHelpers.get_asset_tools().create_asset(
        name, TARGET.rsplit("/", 1)[0], unreal.Material, unreal.MaterialFactoryNew())
    if not isinstance(material, unreal.Material):
        raise RuntimeError("Material creation failed; no retry")
    record["stage"] = "created_unsaved"
    receipt.write_text(json.dumps(record, indent=2), encoding="utf-8")
    material.set_editor_property("blend_mode", unreal.BlendMode.BLEND_OPAQUE)
    material.set_editor_property("two_sided", False)
    material.set_editor_property("tangent_space_normal", False)
    nodes = []

    def node(cls, x, y):
        result = library.create_material_expression(material, cls, x, y)
        if result is None:
            raise RuntimeError("Expression creation failed; partial graph retained, no retry")
        nodes.append(result)
        return result

    def connect(source, target, target_pin, output=""):
        if not library.connect_material_expressions(source, output, target, target_pin):
            raise RuntimeError(f"Failed connection to {target_pin}; no retry")

    def single_input(expression):
        names = library.get_material_expression_input_names(expression)
        if len(names) != 1:
            raise RuntimeError(f"Unexpected input contract: {names}")
        return names[0]

    position = node(unreal.MaterialExpressionPreSkinnedPosition, -1500, 0)
    uv = node(unreal.MaterialExpressionTextureCoordinate, -1500, 220)
    anchors = node(unreal.MaterialExpressionVectorParameter, -1500, 440)
    anchors.set_editor_property("parameter_name", "AnchorOpening")
    anchors.set_editor_property("default_value", unreal.LinearColor(1, 1, 1, 1))
    maximum = node(unreal.MaterialExpressionScalarParameter, -1500, 660)
    maximum.set_editor_property("parameter_name", "MaxApertureRadians")
    maximum.set_editor_property("default_value", 1.0)
    phase = node(unreal.MaterialExpressionScalarParameter, -1500, 880)
    phase.set_editor_property("parameter_name", "PhaseRadians")
    phase.set_editor_property("default_value", 0.0)
    interpolator = node(unreal.MaterialExpressionVertexInterpolator, -1100, 1100)
    connect(position, interpolator, single_input(interpolator))

    def custom(y, description):
        expression = node(unreal.MaterialExpressionCustom, -650, y)
        expression.set_editor_property("description", description)
        expression.set_editor_property("output_type", unreal.CustomMaterialOutputType.CMOT_FLOAT3)
        inputs = []
        for input_name in ("LocalPosition", "UV", "AnchorOpening", "MaxAperture", "PhaseRadians"):
            entry = unreal.CustomInput()
            entry.set_editor_property("input_name", input_name)
            inputs.append(entry)
        expression.set_editor_property("inputs", inputs)
        output = unreal.CustomOutput()
        output.set_editor_property("output_name", "NormalLocal")
        output.set_editor_property("output_type", unreal.CustomMaterialOutputType.CMOT_FLOAT3)
        expression.set_editor_property("additional_outputs", [output])
        expression.set_editor_property("code", code)
        return expression

    vertex = custom(0, "Three-anchor eyelid WPO prototype")
    pixel = custom(1100, "Three-anchor eyelid normal prototype")
    for expression, source in ((vertex, position), (pixel, interpolator)):
        for input_source, pin in ((source, "LocalPosition"), (uv, "UV"),
                                  (anchors, "AnchorOpening"), (maximum, "MaxAperture"),
                                  (phase, "PhaseRadians")):
            connect(input_source, expression, pin)

    for expression, output, prop, y in (
            (vertex, "", unreal.MaterialProperty.MP_WORLD_POSITION_OFFSET, 0),
            (pixel, "NormalLocal", unreal.MaterialProperty.MP_NORMAL, 1100)):
        transform = node(unreal.MaterialExpressionTransform, 0, y)
        transform.set_editor_property("transform_source_type",
                                      unreal.MaterialVectorCoordTransformSource.TRANSFORMSOURCE_LOCAL)
        transform.set_editor_property("transform_type", unreal.MaterialVectorCoordTransform.TRANSFORM_WORLD)
        connect(expression, transform, single_input(transform), output)
        output_node = transform
        if prop == unreal.MaterialProperty.MP_NORMAL:
            output_node = node(unreal.MaterialExpressionNormalize, 400, y)
            connect(transform, output_node, single_input(output_node))
        if not library.connect_material_property(output_node, "", prop):
            raise RuntimeError(f"Failed material property {prop}; no retry")

    tint = node(unreal.MaterialExpressionVectorParameter, 0, 1500)
    tint.set_editor_property("parameter_name", "Tint")
    tint.set_editor_property("default_value", unreal.LinearColor(0.18, 0.035, 0.055, 1))
    roughness = node(unreal.MaterialExpressionScalarParameter, 0, 1750)
    roughness.set_editor_property("parameter_name", "Roughness")
    roughness.set_editor_property("default_value", 0.65)
    if not library.connect_material_property(tint, "", unreal.MaterialProperty.MP_BASE_COLOR):
        raise RuntimeError("BaseColor connection failed")
    if not library.connect_material_property(roughness, "", unreal.MaterialProperty.MP_ROUGHNESS):
        raise RuntimeError("Roughness connection failed")

    after = hashes()
    record.update(stage="graph_created_pending_explicit_compile_save",
                  nodes=len(nodes), protected_after=after,
                  protected_file_hashes_unchanged=(before == after))
    receipt.write_text(json.dumps(record, indent=2), encoding="utf-8")
    if before != after:
        raise RuntimeError("Protected file hashes changed; stop without retry")
    print(json.dumps({"target": TARGET, "nodes": len(nodes), "receipt": str(receipt),
                      "protected_file_hashes_unchanged": True,
                      "assigned": False, "compile_save_pending": True}))


if __name__ == "__main__":
    build()
