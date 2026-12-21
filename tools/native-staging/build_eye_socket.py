"""Create the shell's visual socket in a disposable UE host. Never edit the source skin."""
from pathlib import Path
import unreal as u


def build():
    folder = '/Game/BeholderPrototype/Materials'
    name = 'M_BeholderSocketSkin'
    root = Path(u.Paths.convert_relative_path_to_full(u.Paths.project_dir()))
    assert (root/'StrideParity.uproject').is_file()
    assert not (root/'Content/BeholderPrototype/Materials'/f'{name}.uasset').exists()
    assert not u.EditorAssetLibrary.does_asset_exist(folder+'/'+name)
    skin = u.load_asset(folder+'/M_Claw_Prototype')
    # Start with a fresh masked surface. A duplicate of the legacy opaque
    # skin can retain its opaque fast path even with OpacityMask wired.
    material = u.AssetToolsHelpers.get_asset_tools().create_asset(name, folder, u.Material, u.MaterialFactoryNew())
    assert material and material != skin and material.get_name() == name
    lib = u.MaterialEditingLibrary

    def node(cls, x, y):
        return lib.create_material_expression(material, cls, x, y)

    for y, prop in ((0, u.MaterialProperty.MP_BASE_COLOR), (300, u.MaterialProperty.MP_ROUGHNESS)):
        source = lib.get_material_property_input_node(skin, prop)
        assert isinstance(source, (u.MaterialExpressionScalarParameter, u.MaterialExpressionVectorParameter))
        param = node(type(source), -650, y)
        for field in ('parameter_name', 'default_value'):
            param.set_editor_property(field, source.get_editor_property(field))
        assert lib.connect_material_property(param, '', prop)

    # Evaluate directly in the component's local frame at the shaded pixel.
    local = node(u.MaterialExpressionLocalPosition, -1100, 650)
    axis = node(u.MaterialExpressionVectorParameter, -1100, 900)
    axis.set_editor_property('parameter_name', 'SocketAxis')
    axis.set_editor_property('default_value', u.LinearColor(0, 0, 0, 0))
    mask = node(u.MaterialExpressionCustom, -650, 750)
    mask.set_editor_property('description', 'Single local socket, disabled by a zero axis')
    mask.set_editor_property('output_type', u.CustomMaterialOutputType.CMOT_FLOAT1)
    inputs = []
    for key in ('PositionOS', 'ScaledAxis'):
        entry = u.CustomInput()
        entry.set_editor_property('input_name', key)
        inputs.append(entry)
    mask.set_editor_property('inputs', inputs)
    mask.set_editor_property('code',
        'return dot(normalize(PositionOS.xyz), ScaledAxis.xyz) > 1.0 ? 0.0 : 1.0;')
    assert lib.connect_material_expressions(local, '', mask, 'PositionOS')
    assert lib.connect_material_expressions(axis, '', mask, 'ScaledAxis')
    assert lib.connect_material_property(mask, '', u.MaterialProperty.MP_OPACITY_MASK)
    material.set_editor_property('blend_mode', u.BlendMode.BLEND_MASKED)
    lib.recompile_material(material)
    assert u.EditorAssetLibrary.save_loaded_asset(material, False)


if __name__ == '__main__':
    build()
