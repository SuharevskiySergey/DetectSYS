"""StrideParity: T route, restart, stand switching and unload in one PIE.

Supply tag and end_x. Optional short_finish places the real goal just
past the join in the first PIE run to exercise arrival and StandComplete.
Optional multiplier sets the movement rate in this isolated editor only.
Set require_stroke to check the wall pull and shell travel on all ten edge orders.
"""
import json
import math
import time
import traceback
from pathlib import Path

import unreal as u

home = Path(__file__).parent
assert (home/'StrideParity.uproject').is_file()
level = u.get_editor_subsystem(u.LevelEditorSubsystem)
editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
assert editor.get_editor_world().get_name() == 'Lvl_ThirdPerson'
assert not level.is_in_play_in_editor() and not editor.get_game_world()
course = ({'Cylinder', 'Cylinder2', 'Cylinder3', 'Beholder_Navigation_Goal', 'Beholder_Walk_Start'}
          | {'Sphere'+str(i) for i in (2, 3, 4, 7, 8, 10, 11, 13, 15, 16, 17, 18, 19)}
          | {'bp+Pawn'+str(i) for i in range(4, 16)}
          | {'BP_ObjectToSearch5', 'BP_ObjectToSearch6', 'BP_ObjectToSearch8'})
report = dict(runs=[], samples=[])
arrival = globals().get('short_finish', False)
phase = 'boot'
deadline = time.monotonic()+900


def fixtures(w):
    return [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.Actor) if a.get_actor_label() in course]


def stand(w, number, state):
    global phase, since
    phase = state
    since = u.GameplayStatics.get_time_seconds(w)
    u.SystemLibrary.execute_console_command(w, 'beholder.Stand '+str(number))


def tick(dt):
    global phase, body, nav, arena, ctrl, original, target, last, slot, join, previous, camera, goal, planted, tile
    global released
    try:
        w = editor.get_game_world()
        if phase == 'exit':
            if w or level.is_in_play_in_editor():
                return
            report['finalPIE'] = False
            (home/(tag+'.json')).write_text(json.dumps(report))
            u.unregister_slate_post_tick_callback(handle)
            u.EditorPythonScripting.set_keep_python_script_alive(False)
            return
        assert time.monotonic() < deadline, phase
        if phase == 'boot':
            phase = 'arena'
            level.editor_request_begin_play()
            return
        if not w or not u.GameplayStatics.get_game_state(w):
            assert phase == 'arena'
            return
        pc = u.GameplayStatics.get_player_controller(w, 0)
        now = u.GameplayStatics.get_time_seconds(w)
        tagged = u.GameplayStatics.get_all_actors_with_tag
        if phase == 'arena':
            assert now < 60
            if now < .5:
                return
            actors = {a.get_actor_label(): a for a in u.GameplayStatics.get_all_actors_of_class(w, u.Actor)}
            assert not (actors.keys() & course)
            ctrl = actors['Beholder_Gait_Demo_Controller']
            if ctrl.get_editor_property('DemoResult') != 2:
                return
            target = actors['CombatDummy_Manny']
            arena = actors['Beholder_Gait_Demo']
            original = pc.get_view_target()
            report['arena'] = arena.get_actor_location().to_tuple()
            if 'multiplier' in globals():
                assert 1 <= multiplier <= 5
                u.SystemLibrary.execute_console_command(w, 'beholder.MovementSpeedMultiplier '+str(multiplier))
                assert u.SystemLibrary.get_console_variable_float_value('beholder.MovementSpeedMultiplier') == multiplier
                report['multiplier'] = multiplier
            stand(w, 11, 'cancel')
            return
        assert ctrl.get_editor_property('DemoDestination') == target and arena.get_editor_property('StanceValid')
        assert (arena.get_actor_location()-u.Vector(*report['arena'])).length() < .001
        if phase == 'cancel':
            stand(w, 0, 'cancelled')
            return
        if phase != 'walk':
            assert now-since < 35, phase
        if phase in ('cancelled', 'back'):
            if now-since < 1. or tagged(w, 'BeholderStand') or fixtures(w):
                return
            assert pc.get_view_target() == original
            if phase == 'cancelled':
                stand(w, 11, 'load')
                return
            report['passed'] = True
        elif phase == 'load':
            hosts = tagged(w, 'BeholderWalkStand')
            if not hosts or now-since < .45:
                return
            body, = hosts
            nav, = [a for a in tagged(w, 'BeholderStand') if a != body]
            goal, = tagged(w, 'BeholderWalkFinish')
            start, = tagged(w, 'BeholderWalkStart')
            assert start.get_level() == goal.get_level() != arena.get_level()
            # Count unexpected props too, even if their labels aren't in the inventory.
            built = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.Actor)
                     if a.get_level() == goal.get_level() and
                     (a == start or a.get_components_by_class(u.StaticMeshComponent))]
            assert len(built) == len(course) and {a.get_actor_label() for a in built} == course
            join = start.get_actor_location()
            assert (goal.get_actor_location()-u.Vector(2001457, 8372, 1310.5)).length() < .001
            assert (join-u.Vector(2660, 8372, 1414.99790394961)).length() < .001
            previous = body.get_actor_location()
            assert (previous-join+u.Vector(9600, 0, 0)).length() < .01
            tile, = [a for a in u.GameplayStatics.get_all_actors_of_class(w,u.StaticMeshActor)
                     if (a.get_actor_location()-previous-u.Vector(4360,-135,-110)).length() < .01]
            if arrival and not report['runs']:
                target_pos = goal.get_actor_location()
                target_pos.x = end_x
                assert 'UEDPIE_' in goal.get_path_name() and join.x < end_x < 3300
                goal.static_mesh_component.set_mobility(u.ComponentMobility.MOVABLE)
                goal.set_actor_location(target_pos, False, False)
                assert (goal.get_actor_location()-target_pos).length() < .001
            camera = pc.get_view_target()
            assert camera.get_class().get_name() == 'CameraActor'
            planted = {}
            released = {}
            report['runs'].append(dict(actors=len(built), level=goal.get_path_name(), swings=0,
                                       begun=since, times={}, maxSlip=0., beats=[],
                                       start=previous.to_tuple(), maxDelta=0., events=[], pads=[]))
            slot, last, phase = -1, -1., 'walk'
            return
        elif phase == 'walk':
            p = body.get_actor_location()
            run = report['runs'][-1]
            run['pos'] = p.to_tuple()
            assert list(tagged(w, 'BeholderWalkStand')) == [body] and pc.get_view_target() == camera
            assert nav in tagged(w, 'BeholderStand')
            distance = (p-previous).length()
            run['maxDelta'] = max(run['maxDelta'], distance)
            previous = p
            assert run['maxDelta'] < 55., run
            assert not body.actor_has_tag('StandFailed'), p
            completed = body.actor_has_tag('StandComplete')
            check_arrival = arrival and len(report['runs']) == 1
            assert not completed or check_arrival, p
            assert now-since < 1800.
            if not nav.get_editor_property('Active') and not run['swings']:
                assert now-since < 45
                return
            ids, tips, normals, forces = u.BeholderGaitMathLibrary.claw_contacts(body)
            _, _, _, moving, cursor = u.BeholderGaitMathLibrary.surface_contacts(body)
            x = p.x-run['start'][0]
            pivot = len(ids) == 6 and abs(x-6100) < 2.
            assert body.get_editor_property('StanceValid') and (pivot or len(ids) >= 9), (p, len(ids))
            if 'multiplier' in globals():
                pace = nav.get_editor_property('Pace')
                rate = body.get_editor_property('MovementSpeedMultiplier')
                assert pace == 4 and rate == 3., (pace, rate, p)
                run.setdefault('pace', pace)
                run.setdefault('bodyRate', rate)
            if moving < 0 and cursor == run.get('cursor') and slot < 0:
                run['heldFrames'] = run.get('heldFrames', 0)+1
            run['cursor'] = cursor
            acceleration = u.BeholderGaitMathLibrary.drive_acceleration(body)
            load = u.Vector(0, 0, 1)+acceleration/980.
            state = u.BeholderGaitMathLibrary.gait_motion(body)
            assert state.field_spent <= 5880.00001
            assert all(f.length() <= cap+.001 <= 4910.0011 for f,cap in zip(state.socket_forces,state.leg_limits))
            assert (state.linear_impulse-state.velocity*5.).length() < .005
            assert (state.angular_impulse-state.angular_velocity*50.).length() < .005
            error = (sum(forces, (state.field_force+state.contact_force)/4900.)-load).length()
            run['forceError'] = max(run.get('forceError', 0.), error)
            assert error < .00002, (error, p, moving)
            current = {}
            for k,t in zip(ids,tips):
                digit = len(current.setdefault(k, []))
                if k in planted:
                    run['maxSlip'] = max(run['maxSlip'], (t-planted[k][digit]).length())
                current[k].append(t)
            assert all(len(group) == 3 for group in current.values()) and run['maxSlip'] < .01
            swing = list(u.BeholderGaitMathLibrary.swing_slots(body))
            assert len(swing) <= 2 and not set(current).intersection(swing)
            if moving != slot and moving >= 0:
                assert moving in swing
                rescue = (swing == [0] and 'onTile' in run and 'loss' not in run['events']
                          and not tile.get_actor_enable_collision() and set(current) == {2, 4, 6})
                if not rescue:
                    assert not set(swing).intersection(run.get('lastBeat', []))
                    run['lastBeat'] = swing
                # Различаем короткое продвижение центра и повторный захват
                # на месте. Для этого сравниваем сами три точки до и после.
                beat = dict(x=x, slots=swing, rescue=rescue, displacement={})
                run['beats'].append(beat)
                for k in swing:
                    released[k] = (beat, planted.get(k))
            for k in list(released):
                if k in swing:
                    continue
                beat, before = released.pop(k)
                if before and k in current:
                    beat['displacement'][k] = (sum(current[k], u.Vector())-sum(before, u.Vector())).length()/3.
            pair = run.get('inFlight')
            if pair:
                held = set(pair['held'])
                if swing:
                    assert swing == pair['slots'] and set(current) == held
                    pair['travel'] += distance
                else:
                    assert set(current) in (held, held | set(pair['slots']))
                    pair['after'] = len(current)
                    assert max(pair['before'], pair['after']) == len(held)+2 and pair['travel'] > .05
                    run.setdefault('pairs', []).append(run.pop('inFlight'))
            elif len(swing) == 2:
                assert len(current) == (2 if pivot else 4) and len(set(swing)) == 2 and not set(current).intersection(swing)
                assert set(planted) in (set(current), set(current) | set(swing))
                run['inFlight'] = dict(slots=swing, held=sorted(current), before=len(planted),
                                       travel=0., x=round(p.x-run['start'][0], 2))
            planted = current
            up = body.get_actor_up_vector().z
            events = run['events']
            # На T тип манёвра больше не задаётся тегом цели. Номер в HUD
            # начинается с единицы, а индекс в GaitMotion — с нуля.
            wish = state.selected_goal+1
            order = nav.get_editor_property('CommandGoal')
            if (globals().get('require_stroke', False) and moving >= 0 and order
                    and wish in (10, 11, 12, 13, 15, 16, 18, 19, 20, 21)):
                # These orders share one body, including the incoming stance
                # and leg shapes left by the previous obstacle.
                target_pos = order.get_actor_location()
                height = round(target_pos.z-join.z)
                if x < 5700 and height == -260:
                    index = 'side_return' if 'thick' in events else 'side'
                elif x < 6500:
                    index = 'thick' if x < 5700 else 'thin'
                    if height == 0:
                        index += '_return'
                else:
                    index = 'step'+str(round((target_pos.x-run['start'][0]-6800)/310))
                edge = run.setdefault('transfers', {}).setdefault(index, dict(modes=[], swings=0, travel=0., pairs=0))
                mode = nav.get_editor_property('ActivePace')
                if mode not in edge['modes']:
                    edge['modes'].append(mode)
                if moving != slot:
                    edge['swings'] += 1
                    edge['pairs'] += len(swing) == 2
                else:
                    edge['travel'] += distance
            for mark in (2000,2840,3200,4100,4900,5300,6100,6800,8040,9600,11100,13700,17440,20100):
                if x >= mark-.01:
                    run['times'].setdefault(str(mark), round(now-since, 3))

            def event(name):
                if name not in events:
                    events.append(name)
                    run['times'][name] = round(now-since, 3)

            if x < 2000 and nav.get_editor_property('ActivePace') == 4:
                event('speed')
            if 2000 < x < 2840:
                for tip in tips:
                    for i in range(3):
                        if abs(tip.x-run['start'][0]-2300-i*145) < 51 and abs(tip.z-join.z+101) < .1:
                            if i not in run['pads']:
                                run['pads'].append(i)
            if 2820 < x < 2850:
                # The shell stays upright. Test the supporting plane and
                # the physical sockets actually carrying load instead.
                assert up > (.9659 if moving >= 0 else .999)
                if moving >= 0 and moving != slot and wish in (3, 4):
                    run.setdefault('cornerBeats', []).append(swing)
                if len(ids) == 12 and all(n.x < -.999 for n in normals):
                    assert set(ids) == {4, 5, 6, 7}
                    event('wall')
                if len(ids) == 12 and all(n.z < -.999 for n in normals):
                    assert set(ids) == {1, 3, 5, 7}
                    event('ceiling')
                if 'ceiling' in events and len(ids) == 12 and all(n.z > .999 for n in normals):
                    assert set(ids) == {0, 2, 4, 6}
                    event('floor')
            if 3200 < x < 4100:
                assert all(abs(t.x-run['start'][0]-3635) >= 304.99 for t in tips if t.z < join.z)
                if 3330 < x < 3940 and all(n.z < -.999 for n in normals):
                    assert set(ids) <= {1, 3, 5, 7}
                    if moving < 0 or moving % 2:
                        for i in (0, 2, 4, 6):
                            driver = body.get_editor_property('Driver'+str(i)).get_editor_property('ChildActor')
                            points = driver.get_editor_property('Leg7ZLeg').get_editor_property('Points')
                            assert len(points) == 41 and all(pt == u.Vector() for pt in points)
                        run.setdefault('hanging', [x, x])[1] = x
                        run['minUp'] = min(run.get('minUp', 1.), up)
                        if x-run['hanging'][0] > 200. and run['minUp'] < .9999:
                            event('gap')
            if 4180 < x < 4600:
                assert set(ids) <= {0,2,4,6} and all(i%2 == 0 for i in u.BeholderGaitMathLibrary.swing_slots(body))
            if 4400 < x < 4540 and tile.get_actor_enable_collision() and any(i == 0 and abs(t.z-join.z+105) < .1
                                      and 4300 < t.x-run['start'][0] < 4420 and t.y < join.y
                                      for i,t in zip(ids,tips)):
                run['onTile'] = x
            if ('loss' not in events and 'onTile' in run and 4480 < x < 4540
                    and not tile.get_actor_enable_collision() and moving == 0 and set(ids) == {2,4,6}):
                run['hold'] = p.to_tuple()
                run['lossSpeed'] = state.velocity.to_tuple()
                run['lossTime'] = state.elapsed
                event('loss')
            if 'loss' in events and 'replant' not in events and 0 in current:
                # На ходу до новой посадки остаётся импульс корпуса.
                # При перехвате на трёх опорах проверяем горизонтальный
                # выбег и амортизацию, а не принудительную фиксацию позы.
                dt_loss = state.elapsed-run['lossTime']
                delta = p-u.Vector(*run['hold'])
                drift = delta-u.Vector(*run['lossSpeed'])*dt_loss
                assert len(ids)==12 and set(ids)=={0,2,4,6} and dt_loss > 0.
                assert math.hypot(drift.x, drift.y) < .05, (delta, drift, dt_loss)
                assert -490.*dt_loss**2-.01 <= drift.z <= .01, (delta, drift, dt_loss)
                run['replantSeconds'] = dt_loss
                run['replantDrift'] = delta.to_tuple()
                # Depending on the incoming stride, either a lower deck
                # or the solid edge ahead may be the closest full tripod.
                run['caught'] = [t.to_tuple() for t in current[0]]
                for t in current[0]:
                    inside = 4300 < t.x-run['start'][0] < 4420 and t.y < join.y
                    assert abs(t.z-join.z+(115 if inside else 105)) < .1
                event('replant')
            if abs(x-5300) < 2.:
                if 'side' not in events and {i for i,n in zip(ids,normals) if n.y > .999} == {3,7} and len(ids) == 18:
                    assert p.y < join.y+155 and up > .999
                    run['sideGrip'] = p.y-join.y
                if 'side' not in events and -.99 < up < .99:
                    assert {i for i,n in zip(ids,normals) if n.z > .999} == {2,6}
                    assert {i for i,n in zip(ids,normals) if n.y > .999} == {3,7}
                    assert body.get_actor_up_vector().y > 0.
                    run['pivot'] = True
                if (up < -.999 and set(ids) == {2,3,6,7}
                        and all(n.y > .999 for n in normals)):
                    assert 'sideGrip' in run and run['pivot']
                    event('side_return' if 'thick' in events else 'side')
                if up > .999 and p.z < join.z-519:
                    assert set(ids) == {1,3,5,7} and all(n.z < -.999 for n in normals)
                    event('thick')
                if ('thick' in events and 'thick_return' not in events and up > .999
                        and p.z > join.z-.1 and len(ids) == 12
                        and {i for i,t in zip(ids,tips) if t.y < p.y} == {0,4}):
                    assert set(ids) == {0,2,4,6} and all(n.z > .999 for n in normals)
                    assert all(t.y < p.y if k in (0,4) else t.y > p.y for k,t in zip(ids,tips))
                    event('thick_return')
            if abs(x-6100) < 2.:
                assert all(abs(n.z) > .999 for n in normals)
                center = body.get_editor_property('Shell').get_world_location()
                torque = (state.field_torque+state.contact_torque)/49.
                for i in set(ids):
                    leg = body.get_editor_property('Driver'+str(i)).get_editor_property('ChildActor').get_editor_property('Leg7ZLeg')
                    root = leg.get_editor_property('LegRoot').get_world_location()
                    torque += (root-center).cross(sum((f for k,f in zip(ids,forces) if k==i),u.Vector()))
                error = (torque-u.BeholderGaitMathLibrary.drive_moment(body)).length()
                run['sheetTorqueError'] = max(run.get('sheetTorqueError',0.), error)
                assert error < .001
                top = {k for k,n in zip(ids,normals) if n.z > .999}
                bottom = {k for k,n in zip(ids,normals) if n.z < -.999}
                if top == {0,2,4,6} and not bottom and not swing and abs(p.y-join.y) < .1:
                    # A full turn must restore the footprint, including the
                    # heading of each tripod on the next narrow passage.
                    axes = []
                    for k in sorted(top):
                        driver = body.get_editor_property('Driver'+str(k)).get_editor_property('ChildActor')
                        mount = driver.get_editor_property('Leg7ZLeg').get_editor_property('HeadMount')
                        axes.append(mount.get_forward_vector().to_tuple())
                    if 'thin' not in events:
                        run.setdefault('sheetEntryAxes', axes)
                    elif 'thin_return' not in events:
                        run['sheetTwist'] = [math.degrees(2*math.asin(min(1., math.dist(a,b)*.5)))
                                             for a,b in zip(run['sheetEntryAxes'], axes)]
                        assert max(run['sheetTwist']) < .01, run['sheetTwist']
                back = 'thin' in events
                label = 'sheetBack' if back else 'sheetPivot'
                near, far = (bottom, top) if back else (top, bottom)
                lead, hooks, deep = ({3,7}, {2,6}, {0,4}) if back else ({2,6}, {3,7}, {1,5})
                outward = body.get_actor_up_vector().y * (-1 if back else 1)
                pitch = math.degrees(math.atan2(outward, up)) % 360.
                # At 3 Hz a tick can straddle the horizontal axis. Check
                # a bounded crossing rather than requiring a pose on it.
                last_up = run.get(label+'Up', 1.)
                run[label+'Up'] = up
                rear = {1,5} if back else {0,4}
                if pivot and near:
                    assert near == lead and not far and 43. < pitch < 246.
                    assert not swing or set(swing) in (rear, hooks)
                    if set(swing) == rear:
                        run.setdefault(label+'Push', p.y-join.y)
                    if set(swing) == hooks:
                        assert run[label+'90'] and p.y > join.y+155 and pitch >= 180.
                        run.setdefault(label+'Reach', p.y-join.y)
                    if last_up >= 0. >= up and last_up-up < .5:
                        run[label+'90'] = True
                elif pivot:
                    assert far == hooks and 254. < pitch < 342. and run[label+'Exchange']
                    assert not swing or set(swing) in (lead, deep)
                    if set(swing) == lead:
                        run[label+'Released'] = True
                    if last_up <= 0. <= up and up-last_up < .5:
                        run[label+'270'] = True
                    if set(swing) == deep:
                        assert run[label+'Released']
                        run[label+'Brake'] = True
                elif up > 0. and outward > 0. and near == lead | rear and not far:
                    assert not swing and label+'Push' not in run
                elif near and far:
                    assert abs(pitch-250.) < 4.01 and near == lead and far == hooks and not swing
                    assert len(ids) == 12 and label+'Reach' in run
                    run.setdefault(label+'Grip', p.y-join.y)
                    run[label+'Exchange'] = True
                elif far and not near and label+'Exchange' in run and label not in run:
                    assert pitch >= 341.99 and far == hooks | deep and not swing
                    assert run[label+'270'] and run[label+'Brake']
                    run[label] = True
                # Check each arrival once. The next transfer starts
                # unloading a foot before the shell leaves that position.
                if 'thin' not in events and p.z < join.z-233.99 and abs(p.y-join.y)<.1:
                    assert bottom == {1,3,5,7} and not top and run['sheetPivot']
                    assert up > .999
                    event('thin')
                if ('thin' in events and 'thin_return' not in events and
                        up > .999 and p.z > join.z-.1 and abs(p.y-join.y)<.1):
                    assert top == {0,2,4,6} and not bottom and run['sheetBack'] and 'sheetTwist' in run
                    event('thin_return')
            if 6799 < x < 8041:
                assert all(n.z > .999 for n in normals)
                assert set(ids) <= {0,2,4,6} and (moving < 0 or moving % 2 == 0), (x, moving, ids)
                # Observe both straddled stances on ascent and descent.
                low = min(t.z for t in tips)
                high = max(t.z for t in tips)
                if high-low > 70:
                    bank = min(3, max(0, int((x-6800)/310)))
                    assert abs(high-low-(105 if bank in (0,3) else 75)) < .1
                    if bank not in run.setdefault('steps', []):
                        run['steps'].append(bank)
                if x < 6955 and high > join.z-.1:
                    event('pull')
                if p.z > join.z+179.9:
                    event('summit')
                if 'summit' in events and p.z < join.z+.1:
                    event('down')
            if wish >= 23:
                event('road')
                if check_arrival or wish == 27:
                    assert order == goal
                else:
                    offset = (1400., 3040., 4110., 11000.)[wish-23]
                    assert (order.get_actor_location()-join-u.Vector(offset, 0, 0)).length() < .01
            if p.x > join.x+2.:
                assert 'road' in events
            if moving != slot and moving >= 0:
                run['swings'] += 1
            if now-last > .5 or moving != slot:
                report['samples'].append([len(report['runs']), round(now, 2), *p.to_tuple(), moving, len(ids)])
                last = now
            slot = moving
            if check_arrival:
                if not completed:
                    return
                assert abs(p.x-end_x) < .11 and abs(p.y-join.y) < .11
                assert len(ids) == 12 and nav.get_editor_property('Result') == 2
                assert wish == 23 and state.reached and not nav.get_editor_property('Active')
                assert state.velocity.length() < .001 and state.angular_velocity.length() < .0001
                run['lastWish'] = wish
                run['completed'] = True
            elif p.x < (end_x if len(report['runs']) == 1 else run['start'][0]+60.):
                return
            assert len(tips) >= 9 and run['swings'] > 0 and body.get_editor_property('StanceValid')
            run['elapsed'] = round(now-since, 3)
            run['limbs'] = run['swings'] + len(run.get('pairs', []))
            run['meanForwardCmPerSec'] = round(x/(now-since), 3)
            if len(report['runs']) == 1:
                if end_x > join.x:
                    assert events == ['speed', 'wall', 'ceiling', 'floor', 'gap', 'loss', 'replant',
                                      'side', 'thick', 'side_return', 'thick_return', 'thin', 'thin_return',
                                      'pull', 'summit', 'down', 'road'], events
                    assert run['pads'] == [0, 1, 2]
                    assert run['steps'] == [0, 1, 2, 3]
                    if globals().get('require_stroke', False):
                        # Four face exchanges, six physical transfers each.
                        # On reversal two cross-face transfers are singles.
                        beats = run['cornerBeats']
                        assert len(beats) == 13 and sum(map(len, beats)) == 24, beats
                        transfers = run['transfers']
                        assert set(transfers) == {'side', 'thick', 'side_return', 'thick_return',
                                                  'thin', 'thin_return', 'step1', 'step2', 'step3', 'step4'}
                        for key, part in transfers.items():
                            assert part['travel'] > 1. and part['modes'] == [4], transfers
                            assert part['pairs'] == (0 if key.startswith('step') else 4 if key.startswith('thin') else 2), transfers
                        assert 'inFlight' not in run
                        assert { (r['before'],r['after']) for r in run['pairs'] } == {(4,6),(6,4),(6,6),(4,2),(2,4)}
                stand(w, 11, 'load')
            else:
                stand(w, 10, 'roll')
            return
        elif phase == 'roll':
            if now-since < 1 or not tagged(w, 'BeholderRollStand') or fixtures(w):
                return
            assert not tagged(w, 'BeholderWalkStand')
            assert pc.get_view_target().get_class().get_name() == 'CameraActor'
            stand(w, 0, 'back')
            return
    except Exception:
        report['error'] = traceback.format_exc()
    phase = 'exit'
    if level.is_in_play_in_editor():
        level.editor_request_end_play()


u.EditorPythonScripting.set_keep_python_script_alive(True)
handle = u.register_slate_post_tick_callback(tick)
