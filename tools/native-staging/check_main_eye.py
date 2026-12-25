"""Isolated rendered PIE. Runner injects a unique tag. No level or asset saves."""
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
deadline = time.monotonic()+220
faces = ['+X', '-X', '+Y', '-Y', '+Z', '-Z']
axes = [(1,0,0), (-1,0,0), (0,1,0), (0,-1,0), (0,0,1), (0,0,-1)]
poses = [(3, v) for v in (1., .75, .5, .25, .1, 0., .1, .25, .5, .75, 1.)]
poses += [(i, 1.) for i in (4, 5, 0, 1, 2, 3)]
report = dict(rows=[], poses=[], images=[], gaze=[], closed=[], closed_frames=0)
index, stable = 0, 0
phase = 'boot'
closed_at = None


def inspect_mesh(mesh, opening):
    vertices, triangles, _, _, _ = u.ProceduralMeshLibrary.get_section_from_procedural_mesh(mesh, 0)
    assert max(p.length() for p in vertices) < 1.01
    if opening == 0.:
        # Each blade spans at least 45 degrees all the way to a shared
        # pole in front of the dome. Check the actual triangle fan.
        assert len(vertices) == 1+8*20*17 and len(triangles) == 8*39*16*3
        pole = vertices[0]
        assert pole.x > .555+.441 and pole.y == pole.z == 0.
        triangles = list(triangles)
        assert triangles.count(0) == 8*16
        for k in range(8):
            first = 1+k*20*17
            for j in range(16):
                idx = (k*39*16+j)*3
                assert list(triangles[idx:idx+3]) == [0, first+j+1, first+j]
            for i in range(20):
                start = first+i*17
                a,b = vertices[start],vertices[start+16]
                assert math.atan2(a.y*b.z-a.z*b.y,a.y*b.y+a.z*b.z) > math.pi/4
                assert abs(math.hypot(a.y,a.z)-.505*(i+1)/20) < .00001
        return [pole.to_tuple()]
    assert len(vertices) == 8*22*17 and len(triangles) == 8*21*16*6
    tips = [vertices[i*22*17+17] for i in range(8)]
    for p, q in zip(tips, tips[1:]+tips[:1]):
        r = math.hypot(p.y, p.z)
        assert abs(r - .35*opening) < 1.e-5
        assert abs((p.y*q.y+p.z*q.z)/(r*r)-math.sqrt(.5)) < 1.e-5
    return [p.to_tuple() for p in tips]


def sockets(owner):
    shell = owner.get_editor_property('Shell')
    assert shell.get_material(0).get_name() == 'M_BeholderSixSockets'
    by_face = {}
    for lid in owner.get_components_by_class(u.BeholderMainLid):
        assert lid.get_attach_parent() == shell and lid.component_has_tag('BeholderMainEye')
        assert lid.get_material(0).get_name() == 'M_BeholderMainEye'
        assert lid.get_collision_enabled() == u.CollisionEnabled.NO_COLLISION
        assert lid.get_num_sections() == 1 and lid.is_mesh_section_visible(0)
        assert lid.is_visible() and not lid.hidden_in_game
        pose = lid.get_relative_transform()
        assert pose.translation.length() < .0001
        assert math.dist(pose.scale3d.to_tuple(), (shell.static_mesh.get_bounds().sphere_radius,)*3) < .0001
        normal = pose.rotation.rotate_vector(u.Vector(1, 0, 0)).to_tuple()
        face, = [i for i, axis in enumerate(axes) if math.dist(normal, axis) < .0001]
        assert face not in by_face
        by_face[face] = lid
    assert len(by_face) == 6
    return by_face


def check_editor():
    actor, = [a for a in u.get_editor_subsystem(u.EditorActorSubsystem).get_all_level_actors()
              if a.get_actor_label() == 'Beholder_Gait_Demo']
    assert not any(c.component_has_tag('BeholderGlobe') for c in
                   actor.get_components_by_class(u.ProceduralMeshComponent))
    return {faces[i]: inspect_mesh(lid, 0.) for i, lid in sockets(actor).items()}


def shot(w, key):
    path = home/(tag+'_'+str(key)+'.png')
    report['images'].append(path.name)
    u.SystemLibrary.execute_console_command(w,'Shot -nosuffix filename='+path.as_posix())


def tick(dt):
    global phase, body, control, eyes, lids, globe, camera, index, stable, closed_at, fixed_lid, ball, tris
    try:
        w = editor.get_game_world()
        if phase == 'end':
            if w or level.is_in_play_in_editor():
                return
            u.unregister_slate_post_tick_callback(handle)
            if 'error' not in report:
                try:
                    report['after'] = check_editor()
                    assert report['before'] == report['after']
                    report['passed'] = True
                except Exception:
                    report['error'] = traceback.format_exc()
            report['finalPIE'] = False
            (home/(tag+'.json')).write_text(json.dumps(report))
            u.EditorPythonScripting.set_keep_python_script_alive(False)
            return
        assert time.monotonic() < deadline
        if phase == 'boot':
            report['before'] = check_editor()
            phase = 'setup'
            level.editor_request_begin_play()
            return
        if not w or not u.GameplayStatics.get_game_state(w):
            assert phase == 'setup'
            return
        now = u.GameplayStatics.get_time_seconds(w)
        if phase == 'setup':
            if now < 1.:
                return
            actors = {a.get_actor_label():a for a in u.GameplayStatics.get_all_actors_of_class(w,u.Actor)}
            body = actors['Beholder_Gait_Demo']
            control = actors['Beholder_Gait_Demo_Controller']
            eyes = body.get_component_by_class(u.BeholderEyeControl)
            if not eyes:
                assert now < 15., 'No eye controller on the demo'
                return
            lids = sockets(body)
            globe, = [m for m in body.get_components_by_class(u.ProceduralMeshComponent)
                      if m.component_has_tag('BeholderGlobe')]
            assert globe.get_num_sections() == 1 and globe.get_collision_enabled() == u.CollisionEnabled.NO_COLLISION
            assert globe.get_material(0).get_name() == 'M_BeholderMainEye'
            ball, tris, _, _, _ = u.ProceduralMeshLibrary.get_section_from_procedural_mesh(globe, 0)
            assert len(ball)==63*129+2 and len(tris)==126*128*3
            assert math.dist(ball[0].to_tuple(),(.441,0,0)) < 1.e-5
            assert math.dist(ball[-1].to_tuple(),(-.42,0,0)) < 1.e-5
            assert all(.41999 <= p.length() <= .44101 for p in ball)
            assert not eyes.set_main_eye(-1, 1.) and not eyes.set_main_eye(3, 1.1)
            camera = actors['Beholder_Gait_Camera']
            assert 'UEDPIE_' in camera.get_path_name()
            camera.camera_component.set_field_of_view(42.)
            u.GameplayStatics.get_player_controller(w,0).set_view_target_with_blend(camera)
            phase = 'running'
        assert now < 50. and control.get_editor_property('DemoResult') >= 0
        face = eyes.get_editor_property('MainEyeFace')
        opening = eyes.get_editor_property('MainEyeOpening')
        assert 0 <= face < 6 and 0. <= opening <= 1.
        mesh = lids[face]
        assert sockets(body) == lids and globe.get_attach_parent() == mesh
        assert globe.is_visible() and globe.is_mesh_section_visible(0) and not globe.hidden_in_game
        assert eyes.is_antimagic_active() == (opening == 1.)
        pivot = globe.get_relative_transform()
        assert math.dist(pivot.translation.to_tuple(),(.555,0,0)) < .00001
        aim = pivot.rotation.rotate_vector(u.Vector(1,0,0))
        if not opening:
            report['closed_frames'] += 1
        if report['rows']:
            last = report['rows'][-1]
            if face != last[1]:
                assert last[2] == 0 and closed_at is not None and now-closed_at >= .9999
            if last[2] > 0 and opening == 0:
                closed_at = now
                current, indices, _, _, _ = u.ProceduralMeshLibrary.get_section_from_procedural_mesh(globe, 0)
                assert len(ball) == len(current) and list(indices) == list(tris)
                assert all(a.to_tuple() == b.to_tuple() for a,b in zip(ball,current))
                report['closed'].append([face,now,inspect_mesh(mesh, 0.)])
        report['rows'].append([now,face,opening,body.get_actor_location().x])
        axis = mesh.get_forward_vector()
        pos = body.get_actor_location()
        offset = axis*165.
        if 6 <= index <= 10 or (index == 5 and stable >= 14):
            offset = axis*129. + mesh.get_right_vector()*92.
        if index == len(poses)-1:
            offset = axis*560. + u.Vector(-124,0,92)
        if index in (5, 6, 10) and stable >= 26:
            offset = u.Vector(155, -161, 119)
            axis = u.Vector()
        camera.set_actor_location_and_rotation(pos+offset, (axis*42.-offset).rotator(), False, True)
        if (face,opening) != poses[index]:
            return
        stable += 1
        if index == 0:
            if stable == 1:
                fixed_lid = inspect_mesh(mesh, 1.)
            report['gaze'].append([now,*aim.to_tuple()])
            if stable in (10, 36, 54, 80, 100):
                assert inspect_mesh(mesh, 1.) == fixed_lid
                shot(w,'look'+str(stable))
            if stable > 20 and abs(aim.y) > .14:
                side = 'positive' if aim.y > 0 else 'negative'
                if side not in report and math.dist(aim.to_tuple(),report['gaze'][-5][1:]) < .00001:
                    report[side] = [now,*aim.to_tuple()]
                    assert fixed_lid == inspect_mesh(mesh, 1.)
                    shot(w,side)
            if stable == 160:
                assert 'positive' in report and 'negative' in report
                ys = [r[2] for r in report['gaze']]
                assert min(ys) < -.14 and max(ys) > .14
                assert all(r[1] > .92 for r in report['gaze'])
                assert any(.04 < abs(y) < .13 for y in ys)
        capture = 160 if index == 0 else 9
        if stable < capture:
            return
        if stable == capture:
            report['poses'].append([face,opening,inspect_mesh(mesh, opening)])
            for i, lid in lids.items():
                if i != face:
                    inspect_mesh(lid, 0.)
            shot(w,index)
        if index == 5 and stable == 23:
            shot(w,'closed_side')
        if index in (5, 6, 10):
            if stable == 34:
                shot(w,'overview'+str(index))
            if stable < 39:
                return
        if stable < capture+5:
            return
        stable = 0
        index += 1
        if index < len(poses):
            face, amount = poses[index]
            if index == 11:
                assert eyes.set_main_eye(0, 1.)  # supersede an outstanding request
            u.SystemLibrary.execute_console_command(w, f'beholder.Eye {faces[face]} {amount}')
            assert eyes.get_editor_property('RequestedFace') == face
            assert eyes.get_editor_property('RequestedOpening') == amount
            return
        assert body.get_editor_property('StanceValid')
        assert len(report['closed']) == 7 and report['closed_frames'] >= 6*30
        assert all((home/f).stat().st_size > 1000 for f in report['images'])
    except Exception:
        report['error'] = traceback.format_exc()
    phase = 'end'
    if level.is_in_play_in_editor():
        level.editor_request_end_play()


u.EditorPythonScripting.set_keep_python_script_alive(True)
handle = u.register_slate_post_tick_callback(tick)
