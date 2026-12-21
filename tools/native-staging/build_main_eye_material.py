"""Create-only UE material for the spherical cap and the eight overlapping lids."""
from pathlib import Path
import unreal as u


def build():
    folder = '/Game/BeholderPrototype/Materials'
    name = 'M_BeholderMainEye'
    root = Path(u.Paths.convert_relative_path_to_full(u.Paths.project_dir()))
    assert (root/'StrideParity.uproject').exists()
    assert not u.EditorAssetLibrary.does_asset_exist(folder+'/'+name)
    assert not (root/'Content/BeholderPrototype/Materials'/f'{name}.uasset').exists()
    material = u.AssetToolsHelpers.get_asset_tools().create_asset(
        name, folder, u.Material, u.MaterialFactoryNew())
    assert material
    lib = u.MaterialEditingLibrary
    uv = lib.create_material_expression(material, u.MaterialExpressionTextureCoordinate, -900, 0)
    shader = lib.create_material_expression(material, u.MaterialExpressionCustom, -600, 0)
    shader.set_editor_property('description', 'Main eye: cornea, iris fibres and folded skin')
    pin = u.CustomInput()
    pin.set_editor_property('input_name', 'EyeUV')
    shader.set_editor_property('inputs', [pin])
    shader.set_editor_property('output_type', u.CustomMaterialOutputType.CMOT_FLOAT3)
    props = u.MaterialProperty
    outputs = []
    for label, kind in [('GlossRoughness', u.CustomMaterialOutputType.CMOT_FLOAT1),
                        ('IrisLight', u.CustomMaterialOutputType.CMOT_FLOAT3)]:
        out = u.CustomOutput()
        out.set_editor_property('output_name', label)
        out.set_editor_property('output_type', kind)
        outputs.append(out)
    shader.set_editor_property('additional_outputs', outputs)
    shader.set_editor_property('code', (Path(__file__).parent.parent/'shaders'/
                                         'beholder_main_eye.hlsl').read_text(encoding='utf-8'))
    assert lib.connect_material_expressions(uv, '', shader, 'EyeUV')
    for label, prop in [('', props.MP_BASE_COLOR), ('GlossRoughness', props.MP_ROUGHNESS),
                        ('IrisLight', props.MP_EMISSIVE_COLOR)]:
        assert lib.connect_material_property(shader, label, prop)
    lib.recompile_material(material)
    assert u.EditorAssetLibrary.save_loaded_asset(material, False)
    print('Main eye material saved', material.get_path_name())


if __name__ == '__main__':
    build()
