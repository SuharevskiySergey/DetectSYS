"""Run on the demo level with an exclusive PIE session. Pass output, cases, isolated.

Optional requested_pace taps Ctrl + a number when navigation becomes active.
"""
import json
import time
import traceback
from pathlib import Path

import unreal as u

level = u.get_editor_subsystem(u.LevelEditorSubsystem)
editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
assert not level.is_in_play_in_editor() and not editor.get_game_world()
assert editor.get_editor_world().get_name() == 'Lvl_ThirdPerson'
queue = list(cases)
report = {}
phase = 'boot'
until = time.monotonic()+1050
landmarks = (
    ('Circle_004', u.Vector(-.002413831426, 1.399659140579, 1.405110819841)),
    ('Circle_003', u.Vector(.000040803096, 1.402385046056, 1.402385046056)),
    ('Circle_005', u.Vector(-.000996946584, 1.405689223106, 1.399080617851)),
)


def inspect_pose(world, host, ids, tips, normals):
    """Compare the collision record to the mounted, animated claw bones."""
    drivers = [host.get_editor_property('Driver'+str(i)).get_editor_property('ChildActor') for i in range(8)]
    legs = [d.get_editor_property('Leg7ZLeg') for d in drivers]
    heads = [leg.get_editor_property('HeadModule').get_editor_property('ChildActor') for leg in legs]
    ignored = [host, *drivers, *legs, *heads]
    types = drivers[0].get_editor_property('Leg7InputObjectTypes')
    max_error = 0.
    for slot, head in enumerate(heads):
        if number < 7 and slot % 2:
            continue
        lid = head.get_editor_property('Eyelid')
        assert not u.SystemLibrary.sphere_overlap_components(world, lid.get_world_location(), 6.95, types, None, ignored)
        mesh = head.get_editor_property('HeadMesh')
        for j, i in enumerate(k for k, s in enumerate(ids) if s == slot):
            bone, vertex = landmarks[j]
            assert mesh.get_bone_index(bone) >= 0
            tip = mesh.get_socket_transform(bone, u.RelativeTransformSpace.RTS_WORLD).transform_location(vertex)
            target = tips[i] if normals[i].z > .85 else tips[i]-normals[i]*.8
            max_error = max(max_error, (tip-target).length())
    return max_error


def tick(dt):
    global phase, body, nav, begin, rows, number, check, loss_tile
    try:
        w = editor.get_game_world()
        if phase == 'end':
            if w or level.is_in_play_in_editor():
                return
            u.unregister_slate_post_tick_callback(handle)
            report['finalPIE'] = False
            Path(output).write_text(json.dumps(report))
            if isolated:
                u.EditorPythonScripting.set_keep_python_script_alive(False)
            return
        assert time.monotonic() < until
        if not w or not u.GameplayStatics.get_game_state(w):
            assert phase == 'boot'
            return
        now = u.GameplayStatics.get_time_seconds(w)
        if now < .25:
            return
        if phase == 'boot':
            if isolated:
                control = next(a for a in u.GameplayStatics.get_all_actors_of_class(w, u.Actor)
                               if a.get_actor_label() == 'Beholder_Gait_Demo_Controller')
                control.call_method('StopDemo', (1,))
            phase = 'next'
        if phase == 'next':
            number = queue.pop(0) if queue else 0
            begin = now
            u.SystemLibrary.execute_console_command(w, 'beholder.Stand '+str(number))
            phase = 'find'
            return
        if phase == 'find':
            tagged = u.GameplayStatics.get_all_actors_with_tag(w, 'BeholderStand')
            if not number:
                assert not tagged
                phase = 'end'
                level.editor_request_end_play()
                return
            assert now-begin < 5, [a.get_name() for a in tagged]
            if len(tagged) != 2:
                return
            body, nav = sorted(tagged, key=lambda a: 'Navigator' in a.get_name())
            rows = []
            check = report[number] = dict(samples=rows)
            if 'requested_pace' in globals():
                assert isolated and 'UEDPIE_' in nav.get_path_name() and 0 <= requested_pace <= 5
                check['pace'] = requested_pace
            if number == 7:
                check['phi'] = body.get_editor_property('MaxStepAngle')
            if number == 8:
                check.update(far=3740, finish=3900)
            if number in (7, 8):
                check['pairTracking'] = True
            if number == 9:
                loss_tile, = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.StaticMeshActor)
                         if a.get_actor_location() == body.get_actor_location()+u.Vector(-120,-135,-110)]
            if 'prepare_fixture' in globals():
                prepare_fixture(w, body, number, check)
            phase = 'run'
        loc = body.get_actor_location()
        if 'pace' in check and nav.get_editor_property('Active'):
            if 'pressed' not in check:
                entries = []
                for name in ('LeftControl', ('Zero', 'One', 'Two', 'Three', 'Four', 'Five')[requested_pace]):
                    entry = u.InputToolsetEntry()
                    key = u.Key()
                    key.import_text(name)
                    entry.key, entry.value = key, u.Vector(1, 0, 0)
                    entries.append(entry)
                request = u.InputToolsetApplyInputRequest()
                request.world, request.entries = w, entries
                player_input, = [a for a in u.ObjectIterator(u.InputToolset)
                                 if not a.get_name().startswith('Default__')]
                assert player_input.apply_input(request)
                check['pressed'] = now
            elif now-check['pressed'] > .15:
                assert nav.get_editor_property('Pace') == min(4, check['pace'])
                check.setdefault('confirmed', now)
        ids, tips, normals, forces = u.BeholderGaitMathLibrary.claw_contacts(body)
        _, _, _, moving, cursor = u.BeholderGaitMathLibrary.surface_contacts(body)
        row = dict(t=now-begin, x=loc.x, pos=loc.to_tuple(), up=body.get_actor_up_vector().to_tuple(),
                   acceleration=u.BeholderGaitMathLibrary.drive_acceleration(body).to_tuple(),
                   slot=moving, cur=cursor, stance=body.get_editor_property('StanceValid'),
                   seg=nav.get_editor_property('CompletedSegments'), result=nav.get_editor_property('Result'),
                   toes=[(i, p.to_tuple(), f.to_tuple()) for i,p,f in zip(ids,tips,forces)])
        rows.append(row)
        if ids:
            state = u.BeholderGaitMathLibrary.gait_motion(body)
            roots = {}
            for i in set(ids):
                leg = body.get_editor_property('Driver'+str(i)).get_editor_property('ChildActor').get_editor_property('Leg7ZLeg')
                roots[i] = leg.get_editor_property('LegRoot').get_world_location().to_tuple()
            row.update(roots=roots, field=state.field_force.to_tuple(), fieldTorque=state.field_torque.to_tuple(),
                       pair=[x.to_tuple() for x in (state.field_arm, state.field_positive, state.field_negative)],
                       velocity=state.velocity.to_tuple(), omega=state.angular_velocity.to_tuple(), spent=state.field_spent,
                       limits=list(state.leg_limits), moment=u.BeholderGaitMathLibrary.drive_moment(body).to_tuple(),
                       time=state.elapsed, impulse=state.linear_impulse.to_tuple(), spinImpulse=state.angular_impulse.to_tuple())
        if number in (19, 20, 21):
            row['yaw'] = body.get_actor_rotation().yaw
            if ids:
                eye = body.get_component_by_class(u.BeholderEyeControl)
                row['face'] = eye.main_eye_face
                row['opening'] = eye.main_eye_opening
                globe, = [m for m in body.get_components_by_class(u.ProceduralMeshComponent)
                          if m.component_has_tag('BeholderGlobe')]
                row['gaze'] = globe.get_forward_vector().to_tuple()
                row['eye'] = globe.get_world_location().to_tuple()
            if isolated and globals().get('render') and ids:
                for index, angle in enumerate({19: (30, 85), 20: (80, 170), 21: (15, 43)}[number]):
                    if abs(row['yaw']) >= angle and index not in check.setdefault('shots', []):
                        check['shots'].append(index)
                        target = Path(output).with_suffix('').as_posix()+'_'+str(number)+'_'+str(index)+'.png'
                        u.SystemLibrary.execute_console_command(w, 'Shot -nosuffix filename='+target)
                        break
        if number == 6:
            row['mode'] = nav.get_editor_property('ActivePace')
        if hasattr(u.BeholderGaitMathLibrary, 'swing_slots'):
            row['swing'] = list(u.BeholderGaitMathLibrary.swing_slots(body))
            if len(row['swing']) == 2 and number in (7, 8):
                row['wrists'] = [body.get_editor_property('Driver'+str(i)).get_editor_property('ChildActor')
                                 .get_editor_property('Leg7ZLeg').get_editor_property('HeadMount')
                                 .get_world_location().to_tuple() for i in row['swing']]
        if ids:
            row['boneError'] = inspect_pose(w, body, ids, tips, normals)
            if number == 9:
                if not loss_tile.get_actor_enable_collision():
                    check.setdefault('dropped', row['t'])
                    if isolated and globals().get('render') and moving == 0 and 'shot' not in check:
                        check['shot'] = row['t']
                        u.SystemLibrary.execute_console_command(w, 'Shot -nosuffix filename='+Path(output).with_suffix('.png').as_posix())
                row['folded'] = []
                for i in (1,3,5,7):
                    driver = body.get_editor_property('Driver'+str(i)).get_editor_property('ChildActor')
                    points = driver.get_editor_property('Leg7ZLeg').get_editor_property('Points')
                    if len(points) == 41 and all(p == u.Vector() for p in points):
                        row['folded'].append(i)
            if number == 8 and all(i % 2 for i in ids) and all(i % 2 for i in row['swing']):
                row['folded'] = []
                for i in (0, 2, 4, 6):
                    driver = body.get_editor_property('Driver'+str(i)).get_editor_property('ChildActor')
                    points = driver.get_editor_property('Leg7ZLeg').get_editor_property('Points')
                    if len(points) == 41 and all(p == u.Vector() for p in points):
                        row['folded'].append(i)
        if 'update_fixture' in globals():
            update_fixture(w, body, number, check, row)
        tags = list(map(str, body.tags))
        if 15 <= number <= 18 and ('StandDisturbed' in tags or 'disturbed' in check):
            check.setdefault('disturbed', row['t'])
            row['heads'] = [body.get_editor_property('Driver'+str(i)).get_editor_property('ChildActor')
                            .get_editor_property('Leg7ZLeg').get_editor_property('HeadMount')
                            .get_world_location().to_tuple() for i in (0,2,4,6)]
            if isolated and globals().get('render') and 'shot' not in check and (
                    (number in (15,16) and len(ids)==6 and loc.z<2599.5) or
                    (number==17 and not ids and loc.z<2593.) or (number==18 and loc.y>-4196.)):
                check['shot'] = row['t']
                target = Path(output).with_suffix('').as_posix()+'_'+str(number)+'.png'
                u.SystemLibrary.execute_console_command(w, 'Shot -nosuffix filename='+target)
        if 'turn' in check and len(check['turn']) < 5 and 'StandComplete' in tags and now-begin < 250:
            return
        # The rotating 90-degree step takes longer at 3 Hz than the
        # support exchange. Allow the complete return down the wall.
        if 'StandFailed' in tags or 'StandComplete' in tags or now-begin > (265 if number in (7, 8) else 160):
            check['passed'] = 'StandComplete' in tags
            if 'pace' in check:
                assert 'confirmed' in check
            if check['passed'] and number >= 7:
                for i in (1, 3, 5, 7):
                    driver = body.get_editor_property('Driver'+str(i)).get_editor_property('ChildActor')
                    points = driver.get_editor_property('Leg7ZLeg').get_editor_property('Points')
                    assert len(points) == 41 and all(p == u.Vector() for p in points)
            check['view'] = u.GameplayStatics.get_player_controller(w, 0).get_view_target().get_class().get_name()
            phase = 'next'
    except Exception:
        report['error'] = traceback.format_exc()
        phase = 'end'
        if level.is_in_play_in_editor():
            level.editor_request_end_play()


if isolated:
    u.EditorPythonScripting.set_keep_python_script_alive(True)
handle = u.register_slate_post_tick_callback(tick)
level.editor_request_begin_play()
