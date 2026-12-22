"""Create the standalone socket film material in the isolated UE project."""
from pathlib import Path
import unreal as u


def build():
    root = Path(u.Paths.convert_relative_path_to_full(u.Paths.project_dir()))
    assert (root/'StrideParity.uproject').is_file()
    folder = '/Game/BeholderPrototype/Materials'
    name = 'M_BeholderSocketFilm'
    assert not u.EditorAssetLibrary.does_asset_exist(folder+'/'+name)
    assert not (root/'Content/BeholderPrototype/Materials'/f'{name}.uasset').exists()
    code = (root/'tools/shaders/beholder_socket_film.hlsl').read_text(encoding='utf-8')
    mat = u.AssetToolsHelpers.get_asset_tools().create_asset(name, folder, u.Material, u.MaterialFactoryNew())
    assert mat
    lib = u.MaterialEditingLibrary
    uv = lib.create_material_expression(mat, u.MaterialExpressionTextureCoordinate, -760, 40)
    shader = lib.create_material_expression(mat, u.MaterialExpressionCustom, -500, 40)
    pin = u.CustomInput()
    pin.set_editor_property('input_name', 'FilmUV')
    gloss = u.CustomOutput()
    gloss.set_editor_property('output_name', 'FilmRoughness')
    gloss.set_editor_property('output_type', u.CustomMaterialOutputType.CMOT_FLOAT1)
    shader.set_editor_property('inputs', [pin])
    shader.set_editor_property('output_type', u.CustomMaterialOutputType.CMOT_FLOAT3)
    shader.set_editor_property('additional_outputs', [gloss])
    shader.set_editor_property('description', 'Socket film: branching veins and wet highlights')
    shader.set_editor_property('code', code)
    assert lib.connect_material_expressions(uv, '', shader, 'FilmUV')
    assert lib.connect_material_property(shader, '', u.MaterialProperty.MP_BASE_COLOR)
    assert lib.connect_material_property(shader, 'FilmRoughness', u.MaterialProperty.MP_ROUGHNESS)
    errors = list(lib.recompile_material(mat))
    assert not errors and not lib.get_material_error_expressions(mat), errors
    assert u.EditorAssetLibrary.save_loaded_asset(mat, False)
    print('Socket film compiled and saved', mat.get_path_name())


if __name__ == '__main__':
    build()
