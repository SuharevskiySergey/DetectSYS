"""One-time BP_BeholderEight migration in a fresh, rendered StrideParity copy."""
from pathlib import Path
import json
import traceback

import unreal as u


home = Path(u.Paths.convert_relative_path_to_full(u.Paths.project_dir())).resolve()
assert (home / 'StrideParity.uproject').is_file() and Path(__file__).resolve().parent == home
assert not u.get_editor_subsystem(u.UnrealEditorSubsystem).get_game_world()
folder = '/Game/BeholderPrototype/Materials'
body = '/Game/BeholderPrototype/PointChain/Independent/BP_BeholderEight'
skin_name = 'M_BeholderSixSockets'
faces = (
    ('MainLidPX', u.Vector(1, 0, 0)), ('MainLidNX', -u.Vector(1, 0, 0)),
    ('MainLidPY', u.Vector(0, 1, 0)), ('MainLidNY', -u.Vector(0, 1, 0)),
    ('MainLidPZ', u.Vector(0, 0, 1)), ('MainLidNZ', -u.Vector(0, 0, 1)),
)


def build_skin(original):
    """Apply the existing circular cutout to all six local axes at once."""
    lib = u.MaterialEditingLibrary
    material = u.AssetToolsHelpers.get_asset_tools().create_asset(
        skin_name, folder, u.Material, u.MaterialFactoryNew())
    assert material
    material.set_editor_property('blend_mode', u.BlendMode.BLEND_MASKED)
    props = u.MaterialProperty
    for y, prop in ((0, props.MP_BASE_COLOR), (300, props.MP_ROUGHNESS)):
        src = lib.get_material_property_input_node(original, prop)
        assert isinstance(src, (u.MaterialExpressionScalarParameter, u.MaterialExpressionVectorParameter))
        dst = lib.create_material_expression(material, type(src), -650, y)
        for field in ('parameter_name', 'default_value'):
            dst.set_editor_property(field, src.get_editor_property(field))
        assert lib.connect_material_property(dst, '', prop)

    local = lib.create_material_expression(material, u.MaterialExpressionLocalPosition, -1100, 650)
    mask = lib.create_material_expression(material, u.MaterialExpressionCustom, -650, 650)
    mask.set_editor_property('description', 'Six fixed eyelids in Shell space')
    mask.set_editor_property('output_type', u.CustomMaterialOutputType.CMOT_FLOAT1)
    pin = u.CustomInput()
    pin.set_editor_property('input_name', 'PositionOS')
    mask.set_editor_property('inputs', [pin])
    mask.set_editor_property('code', '''float3 n = abs(normalize(PositionOS.xyz));
return max(n.x, max(n.y, n.z)) > sqrt(1.0 - 0.437 * 0.437) ? 0.0 : 1.0;''')
    assert lib.connect_material_expressions(local, '', mask, 'PositionOS')
    assert lib.connect_material_property(mask, '', props.MP_OPACITY_MASK)
    lib.recompile_material(material)
    return material


def migrate():
    assert not u.EditorAssetLibrary.does_asset_exist(folder + '/' + skin_name)
    bp = u.load_asset(body)
    tissue = u.load_asset(folder + '/M_BeholderMainEye')
    assert bp and tissue
    sub = u.get_engine_subsystem(u.SubobjectDataSubsystem)
    fn = u.SubobjectDataBlueprintFunctionLibrary

    def nodes():
        handles = sub.k2_gather_subobject_data_for_blueprint(bp)
        return {str(fn.get_variable_name(fn.get_data(h))): h for h in handles}

    def template(handle):
        return fn.get_object_for_blueprint(fn.get_data(handle), bp)

    old = nodes()
    assert not set(dict(faces)).intersection(old)
    shell = template(old['Shell'])
    assert shell.get_material(0).get_name() == 'M_Claw_Prototype'
    radius = shell.static_mesh.get_bounds().sphere_radius
    skin = build_skin(shell.get_material(0))
    for name, axis in faces:
        parent = nodes()['Shell']
        params = u.AddNewSubobjectParams()
        params.set_editor_property('parent_handle', parent)
        params.set_editor_property('blueprint_context', bp)
        params.set_editor_property('new_class', u.BeholderMainLid)
        params.set_editor_property('conform_transform_to_parent', False)
        handle, reason = sub.add_new_subobject(params)
        assert fn.is_handle_valid(handle), str(reason)
        assert sub.rename_subobject(handle, name)
        lid = template(nodes()[name])
        assert isinstance(lid, u.BeholderMainLid)
        lid.set_editor_property('relative_location', u.Vector())
        lid.set_editor_property('relative_rotation', axis.rotator())
        lid.set_editor_property('relative_scale3d', u.Vector(radius, radius, radius))
        # The template has no mesh sections until an instance registers.
        lid.set_material(0, tissue)
        assert lid.get_material(0) == tissue, (name, lid.get_path_name())
    template(nodes()['Shell']).set_editor_property('override_materials', [skin])
    u.BlueprintEditorLibrary.compile_blueprint(bp)

    new = nodes()
    assert new.keys() - old.keys() == set(dict(faces)) and not old.keys() - new.keys()
    assert template(new['Shell']).get_material(0) == skin
    for name, axis in faces:
        data = fn.get_data(new[name])
        assert str(fn.get_variable_name(fn.get_data(fn.get_parent_handle(data)))) == 'Shell'
        lid = template(new[name])
        assert lid.get_material(0) == tissue, (name, lid.get_path_name(), lid.get_material(0))
        assert lid.get_collision_enabled() == u.CollisionEnabled.NO_COLLISION, (name, lid.get_collision_enabled())
        assert (lid.get_relative_transform().rotation.rotate_vector(u.Vector(1, 0, 0)) - axis).length() < .00001
    assert u.EditorAssetLibrary.save_loaded_asset(skin, False)
    assert u.EditorAssetLibrary.save_loaded_asset(bp, False)
    return dict(passed=True, blueprint=body, material=skin.get_path_name(), lids=list(dict(faces)), radius=radius)


try:
    report = migrate()
except Exception:
    report = dict(error=traceback.format_exc())
    u.log_error(report['error'])
(home / (tag + '.json')).write_text(json.dumps(report, indent=2))
