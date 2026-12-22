"""Rendered gait check in StrideParity only. Runner injects the unique tag."""
from pathlib import Path
import json
import math
import time
import traceback
import unreal as u

home = Path(u.Paths.convert_relative_path_to_full(u.Paths.project_dir())).resolve()
assert (home/'StrideParity.uproject').exists() and Path(__file__).resolve().parent == home
level = u.get_editor_subsystem(u.LevelEditorSubsystem)
editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
assert not level.is_in_play_in_editor() and not editor.get_game_world()
report = dict(images=[], samples=[], passed=False)
deadline = time.monotonic()+360
phase = 'boot'
mesh_data = u.ProceduralMeshLibrary.get_section_from_procedural_mesh


def inspect(body):
    assert any(p.component_has_tag('BeholderGlobe') and p.is_visible()
               for p in body.get_components_by_class(u.ProceduralMeshComponent))
    result = []
    for k in range(8):
        driver = body.get_editor_property(f'Driver{k}').get_editor_property('ChildActor')
        skin = driver.get_editor_property('Leg7Skin')
        assert skin.get_num_sections() == 2 and skin.is_mesh_section_visible(1), (k, skin.get_num_sections())
        assert skin.get_collision_enabled() == u.CollisionEnabled.NO_COLLISION
        assert skin.get_material(1).get_name() == 'M_BeholderSocketFilm'
        assert skin.get_material(0).get_name() == 'M_Claw_Prototype'
        v, ix, normals, uv, _ = mesh_data(skin, 1)
        assert len(v) == 555 and len(ix) == 3024
        assert abs(v[0].x+2.) < .001 and abs(v[0].y-63.) < .001
        for i in range(15):
            j = 37*i
            assert (v[j]-v[j+36]).length() < .001
            assert abs(uv[j+36].x-uv[j].x-1.) < .0001 and abs(uv[j].y-i/14.) < .0001
            assert abs(normals[j].length()-1.) < .001
        cuff = (v[518]+v[536])*.5
        shaft = mesh_data(skin, 0)[0]
        points = driver.get_editor_property('Leg7ZLeg').get_editor_property('Points')
        arc = sum((b-a).length() for a, b in zip(points, list(points)[1:]))
        if arc < .01:
            assert not len(shaft) and abs(cuff.x-1.8) < .001
        elif arc > 400.:
            sides = len(shaft)//41
            assert sides in (8, 16), (k, len(shaft))
            assert abs((shaft[0]-shaft[sides//2]).length()-30.) < .001
            assert abs((shaft[-1]-shaft[-1-sides//2]).length()-20.) < .001
            assert 0. < cuff.length() < arc*.55
        result.append([round(arc*.25, 3), round(cuff.length()*.25, 3)])
    return result


def shot(world, name):
    target = home/f'{tag}_{name}.png'
    report['images'].append(target.name)
    u.SystemLibrary.execute_console_command(world, 'Shot -nosuffix filename='+target.as_posix())


def tick(dt):
    global phase, road, start, stand, next_read, finish
    try:
        w = editor.get_game_world()
        if phase == 'end':
            if w or level.is_in_play_in_editor():
                return
            u.unregister_slate_post_tick_callback(handle)
            report['finalPIE'] = False
            (home/(tag+'.json')).write_text(json.dumps(report))
            u.EditorPythonScripting.set_keep_python_script_alive(False)
            return
        assert time.monotonic() < deadline
        if phase == 'boot':
            phase = 'setup'
            level.editor_request_begin_play()
            return
        if not w or not u.GameplayStatics.get_game_state(w):
            assert phase == 'setup'
            return
        now = u.GameplayStatics.get_time_seconds(w)
        assert now < 155.
        if phase == 'setup':
            if now < 5.:
                return
            road = next(a for a in u.GameplayStatics.get_all_actors_of_class(w, u.Actor)
                        if a.get_actor_label() == 'Beholder_Gait_Demo')
            report['road'] = inspect(road)
            assert all(pair[0] == 0. for pair in report['road'][1::2])
            u.SystemLibrary.execute_console_command(w, 'beholder.Stand 8')
            phase = 'wait'
            return
        if phase == 'wait':
            stand = next((a for a in u.GameplayStatics.get_all_actors_of_class(w, type(road))
                          if a.actor_has_tag('BeholderStand')), None)
            if not stand:
                assert now < 10.
                return
            phase = 'cross'
            start = stand.get_actor_location()
            next_read = now+1.
        if phase == 'cross':
            if now < next_read:
                return
            next_read = now+.5
            limbs = inspect(stand)
            x = stand.get_actor_location().x-start.x
            report['samples'].append([now, x, limbs])
            if not report['images'] and min(p[1] for p in limbs) > 30.:
                shot(w, 'extended')
            if len(report['images']) == 1 and x > 100.:
                camera = u.GameplayStatics.get_player_controller(w, 0).get_view_target()
                camera.camera_component.set_field_of_view(26.)
                shot(w, 'detail')
            if not stand.actor_has_tag('StandComplete'):
                return
            assert x > 359. and len(report['images']) == 2
            shot(w, 'finish')
            phase = 'check'
            finish = now+1.
        if now < finish:
            return
        report['final'] = inspect(stand)
        assert all(pair[0] == 0. for pair in report['final'][1::2]), report['final']
        assert all(0.26 < cuff/arc < .31 for arc, cuff in report['final'][::2])
        assert all((home/f).stat().st_size > 1000 for f in report['images'])
        report['passed'] = True
    except Exception:
        report['error'] = traceback.format_exc()
    phase = 'end'
    level.editor_request_end_play()


u.EditorPythonScripting.set_keep_python_script_alive(True)
handle = u.register_slate_post_tick_callback(tick)
