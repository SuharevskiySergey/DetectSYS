"""Create the movable, noncolliding head-target guide on the eye stand only."""
import math
from pathlib import Path

import unreal as u

BASE = '/Game/BeholderPrototype/PointChain/BodyStand/'
MAP = 'Lvl_BeholderLeg7EyeStand'
MESH = 'SM_Leg7HeadTargetContour'
TAG = 'Leg7HeadTargetContour'


def write_obj(path):
    vertices, uvs, faces = [], [], []

    def ring(axis, x, radius):
        start = len(vertices)+1
        uv_start = len(uvs)+1
        uvs.extend((i/64, j/8) for i in range(65) for j in range(9))
        for i in range(64):
            a = math.tau*i/64
            for j in range(8):
                b = math.tau*j/8
                r = radius + .16*math.cos(b)
                p = (r*math.cos(a), r*math.sin(a), .16*math.sin(b))
                vertices.append((p[2]+x,p[0],p[1]) if axis == 0 else
                                (p[1]+x,p[2],p[0]) if axis == 1 else (p[0]+x,p[1],p[2]))
        for i in range(64):
            for j in range(8):
                def k(di, dj):
                    return (start + 8*((i+di)%64) + (j+dj)%8,
                            uv_start + 9*(i+di) + j+dj)
                faces.extend(((k(0,0),k(1,0),k(1,1)), (k(0,0),k(1,1),k(0,1))))

    for axis in range(3):
        ring(axis, 0., 6.25)
    ring(0, 8.5, 1.1)  # The small ring marks the target's forward side.
    lines = ['o ' + MESH]
    lines.extend('v %.8f %.8f %.8f' % p for p in vertices)
    lines.extend('vt %.8f %.8f' % p for p in uvs)
    lines.append('s 1')
    lines.extend('f ' + ' '.join('%d/%d' % corner for corner in f) for f in faces)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x', encoding='ascii') as fp:
        fp.write('\n'.join(lines)+'\n')


def build(*, refresh_uvs=False):
    ed = u.get_editor_subsystem(u.UnrealEditorSubsystem)
    levels = u.get_editor_subsystem(u.LevelEditorSubsystem)
    actors = u.get_editor_subsystem(u.EditorActorSubsystem)
    assert not levels.is_in_play_in_editor() and ed.get_game_world() is None
    world = ed.get_editor_world()
    assert world.get_path_name() == BASE+MAP+'.'+MAP
    assert not u.EditorLoadingAndSavingUtils.get_dirty_map_packages()
    existing = actors.get_all_level_actors()
    targets = [a for a in existing if a.actor_has_tag(u.Name(TAG))]
    assert len(targets) == int(refresh_uvs)
    owner, = [a for a in existing if a.actor_has_tag(u.Name('BeholderBodyStandQuery'))]
    shell = owner.get_editor_property('static_mesh_component')
    tf = shell.get_world_transform()
    assert (tf.scale3d.x, tf.scale3d.y, tf.scale3d.z) == (.25,)*3
    assert u.EditorAssetLibrary.does_asset_exist(BASE+MESH) == refresh_uvs
    material = u.load_asset('/Game/BeholderPrototype/Materials/M_EyeIris_Prototype')
    assert material
    source = Path(u.Paths.project_saved_dir()).resolve() / 'Generated' / (MESH+'.obj')
    if refresh_uvs:
        target, = targets
        component = target.get_editor_property('static_mesh_component')
        original = component.get_editor_property('static_mesh')
        assert original.get_path_name() == BASE+MESH+'.'+MESH
        assert Path(original.get_editor_property('asset_import_data').get_first_filename()).resolve() == source
        assert component.get_collision_enabled() == u.CollisionEnabled.NO_COLLISION
        source = source.with_name(MESH+'_UV.obj')
    write_obj(source)
    options = u.FbxImportUI()
    options.automated_import_should_detect_type = False
    options.import_mesh = True
    options.import_as_skeletal = False
    options.mesh_type_to_import = u.FBXImportType.FBXIT_STATIC_MESH
    options.import_materials = False
    options.import_textures = False
    options.static_mesh_import_data.auto_generate_collision = False
    options.static_mesh_import_data.convert_scene = False
    options.static_mesh_import_data.convert_scene_unit = False
    options.static_mesh_import_data.generate_lightmap_u_vs = True
    task = u.AssetImportTask()
    task.filename = str(source)
    task.destination_path = BASE.rstrip('/')
    task.destination_name = MESH
    task.automated = True
    task.replace_existing = refresh_uvs
    task.replace_existing_settings = refresh_uvs
    task.save = False
    task.factory = u.FbxFactory()
    task.options = options
    u.AssetToolsHelpers.get_asset_tools().import_asset_tasks([task])
    mesh = u.load_asset(BASE+MESH)
    assert isinstance(mesh, u.StaticMesh)
    mesh.set_material(0, material)
    if refresh_uvs:
        assert component.get_editor_property('static_mesh') == mesh
        assert Path(mesh.get_editor_property('asset_import_data').get_first_filename()).resolve() == source
        assert u.EditorAssetLibrary.save_loaded_asset(mesh)
        print(f'LEG7_HEAD_TARGET_UVS_SAVED {mesh.get_path_name()}')
        return

    radial = u.Vector(*(1/math.sqrt(3),)*3)
    side = u.Vector(-1/math.sqrt(2), 1/math.sqrt(2), 0.)
    local_origin = u.Vector(*(110.151412,)*3)
    loc = tf.transform_location(local_origin + radial*820. + side*120.)
    direction = radial*math.cos(math.radians(12)) - side*math.sin(math.radians(12))
    forward = u.MathLibrary.quat_rotate_vector(tf.rotation, direction)
    with u.ScopedEditorTransaction('Add Leg7 head target contour'):
        target = actors.spawn_actor_from_class(u.StaticMeshActor,loc,u.MathLibrary.make_rot_from_x(forward))
        assert target and target.get_world() == world
        target.set_actor_label('Leg7_HeadTargetContour')
        target.set_editor_property('tags', [u.Name(TAG), u.Name('mcp.placement.ok')])
        component = target.get_editor_property('static_mesh_component')
        component.set_mobility(u.ComponentMobility.MOVABLE)
        component.set_collision_profile_name(u.Name('NoCollision'))
        component.set_editor_property('generate_overlap_events', False)
        assert component.set_static_mesh(mesh)
        component.set_collision_enabled(u.CollisionEnabled.NO_COLLISION)
        assert component.get_collision_enabled() == u.CollisionEnabled.NO_COLLISION and component.is_visible()
    assert u.EditorAssetLibrary.save_loaded_asset(mesh)
    assert levels.save_current_level()
    print(f'LEG7_HEAD_TARGET_SAVED path={target.get_path_name()} location={loc} forward={forward}')


if __name__ == '__main__':
    build()
