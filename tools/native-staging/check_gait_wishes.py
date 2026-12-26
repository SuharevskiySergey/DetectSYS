"""Последовательность желаний T. Только временный мир PIE в StrideParity."""
import json
from pathlib import Path
import time
import traceback

import unreal as u

home = Path(u.Paths.convert_relative_path_to_full(u.Paths.project_dir())).resolve()
assert home == Path(__file__).resolve().parent and (home/'StrideParity.uproject').is_file()
level = u.get_editor_subsystem(u.LevelEditorSubsystem)
editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
api = u.BeholderGaitMathLibrary
assert not editor.get_game_world() and not level.is_in_play_in_editor()
deadline = time.monotonic()+1010
mode = case.removesuffix('slow').removesuffix('fast').removesuffix('view')
phase = 'boot'
report = dict(case=case, points=[], rows=[], images=[], maxSlip=0., frames=0, peakForce=0., legs=[])
before = {}
previous = -1
last = -1.
off = mode in ('bare', 'blocked', 'retry')
mounts = []
points = [
    (2000, 0, 0), (2840, 0, 0), (2828, 0, 80), (2840, 0, 0),
    (3200, 0, 0), (4100, 0, 0), (4180, 0, 0), (4600, 0, 0),
    (5300, 0, 0), (5300, 260, -260), (5300, 0, -520), (5300, 260, -260),
    (5300, 0, 0), (6100, 0, 0), (6100, 0, -234), (6100, 0, 0),
    (6800, 0, 0), (7110, 0, 105), (7420, 0, 180), (7730, 0, 105),
    (8040, 0, 0), (9600, 0, 0), (11000, 0, 0), (12640, 0, 0), (13710, 0, 0),
    (20600, 0, 0), (2008397, 0, 0)]


def press(w, name):
    key = u.Key()
    key.import_text(name)
    entry = u.InputToolsetEntry()
    entry.key, entry.value = key, u.Vector(1, 0, 0)
    request = u.InputToolsetApplyInputRequest()
    request.world, request.entries = w, [entry]
    player, = [p for p in u.ObjectIterator(u.InputToolset) if not p.get_name().startswith('Default__')]
    assert player.apply_input(request)


def check_reach(s, ids, forces, swing):
    """Сверка по опубликованным точкам и гнёздам, независимо от LegLimits."""
    center = body.get_editor_property('Shell').get_world_location()
    moment = (s.field_torque+s.contact_torque)/49.
    audit = report.setdefault('audit', dict(chains=0, loaded=0, moment=0., longest=0.))
    for i in (0, 2, 4, 6):
        driver = body.get_editor_property('Driver'+str(i)).get_editor_property('ChildActor')
        leg = driver.get_editor_property('Leg7ZLeg')
        frame = leg.get_editor_property('LegRoot').get_world_transform()
        points = list(leg.get_editor_property('Points'))
        limit = leg.get_editor_property('RuntimeMaxLength')
        assert len(points) == 41 and abs(limit*frame.scale3d.x*40.-250.) < .001
        longest = max((b-a).length() for a, b in zip(points, points[1:]))
        assert longest <= limit+.00001
        audit['longest'] = max(audit['longest'], longest*frame.scale3d.x)
        audit['chains'] += 1
        load = sum((v for j, v in zip(ids, forces) if j == i), u.Vector())
        f = s.socket_forces[i]
        assert (load*4900.-f).length() < .001
        moment += (frame.translation-center).cross(load)
        if f.length() > .001:
            assert i not in swing
            axis = f/f.length()
            arm = max((frame.transform_location(v)-frame.translation).cross(axis).length() for v in points)
            margin = 4910.*max(0., 1.-arm/(40.*limit*frame.scale3d.x))-f.length()
            assert margin >= -.01
            audit['loaded'] += 1
            audit['margin'] = min(audit.get('margin', margin), margin)
    audit['moment'] = max(audit['moment'], (moment-api.drive_moment(body)).length())
    assert audit['moment'] < .001


def change_tempo(w, s, x, swing):
    """После измерения старого интервала задать предел для следующего."""
    global measure_force_rate
    changes = globals().get('tempo_changes', ())
    if not changes:
        return
    index = len(report.setdefault('tempo', []))
    if index >= len(changes):
        return
    distance, phase_name, rate, speed = changes[index]
    if x < distance or phase_name not in ('any', 'swing' if swing else 'hold'):
        return
    for key, value in [('beholder.LegForceRate', rate), ('beholder.WalkSpeed', speed)]:
        if value is not None:
            assert value > 0.
            u.SystemLibrary.execute_console_command(w, key+' '+str(value))
            assert abs(u.SystemLibrary.get_console_variable_float_value(key)-value) < .00001
    measure_force_rate = u.SystemLibrary.get_console_variable_float_value('beholder.LegForceRate')
    report['tempo'].append([s.elapsed, x, s.velocity.x, swing, measure_force_rate,
                            u.SystemLibrary.get_console_variable_float_value('beholder.WalkSpeed')])


def observe(w, now):
    global previous, before, off
    p = body.get_editor_property('Shell').get_world_location()-origin
    s = api.gait_motion(body)
    n = s.selected_goal
    if globals().get('measure_force_rate') and len(s.socket_forces) == 8:
        prev = report.get('force_sample')
        report['force_sample'] = [s.elapsed, [v.to_tuple() for v in s.socket_forces]]
        if prev:
            dt = s.elapsed-prev[0]
            assert dt >= 0.
            for slot, (v, f) in enumerate(zip(prev[1], s.socket_forces)):
                change = (f-u.Vector(*v)).length()
                # На участке с разрушаемой плиткой исчезновение реакции
                # допустимо только у действительно сорванной лапы.
                if (n == 7 and not tile.get_actor_enable_collision() and f.length() == 0. and change and
                        any(4300. < tip.x-origin.x < 4420. and tip.y < origin.y and
                            abs(tip.z-origin.z+105.) < 1. for tip in before.get(slot, []))):
                    continue
                assert change <= measure_force_rate*dt+.0001, (slot, dt, change, v, f)
                if dt:
                    key = 'deployment_rate' if n < 0 and previous < 0 else 'movement_rate'
                    report[key] = max(report.get(key, 0.), change/dt)
                    maxima = report.setdefault('rate_by_slot', [0.]*8)
                    maxima[slot] = max(maxima[slot], change/dt)
    failed = body.actor_has_tag('StandFailed')
    if n < 0 and previous < 0:
        assert not failed and now-start < 25.
        return False
    ids, tips, normals, forces = api.claw_contacts(body)
    swing = list(api.swing_slots(body))
    held = sorted(set(ids))
    planted = sorted(s.planted_slots)
    if globals().get('measure_stride') and n == 0:
        # Сравнивать реальный ход и импульс, в том числе пока все кисти
        # стоят на месте. Редкие строки основного отчёта пропускают касания.
        report.setdefault('stride', []).append([
            now-start, s.elapsed, p.x, s.velocity.x, s.linear_impulse.x, swing, planted,
            [v.z for v in s.socket_forces], s.field_spent])
        if swing:
            assert len(swing) == 1 and len(planted) == 3
            assert not s.socket_forces[swing[0]].length()
            if globals().get('measure_reach'):
                assert len(held) == 3 and all(s.socket_forces[i].length() > 0. for i in held)
        if globals().get('measure_reach'):
            check_reach(s, ids, forces, swing)
            report.setdefault('reach', []).append([
                s.elapsed, p.x, s.velocity.x, swing, [v.to_tuple() for v in s.socket_forces],
                list(s.leg_limits), s.field_spent])
    report['frames'] += 1
    report['legs'] = sorted(set(report['legs']).union(held))
    if globals().get('collect_pacing', False):
        if not mounts:
            for i in range(8):
                driver = body.get_editor_property('Driver'+str(i)).get_editor_property('ChildActor')
                mounts.append(driver.get_editor_property('Leg7ZLeg').get_editor_property('HeadMount'))
        camera = u.GameplayStatics.get_player_camera_manager(w, 0)
        report.setdefault('pacing', []).append([
            now-start, s.elapsed, n, p.to_tuple(), s.velocity.to_tuple(), swing, held,
            (camera.get_camera_location()-origin).to_tuple(), camera.get_camera_rotation().to_tuple(),
            [(m.get_world_location()-origin).to_tuple() for m in mounts], time.monotonic()])
    row = [now-start, n, p.to_tuple(), body.get_actor_rotation().to_tuple(), s.velocity.to_tuple(),
           s.angular_velocity.to_tuple(), str(s.method), s.reached, s.suppressed, held, swing, s.elapsed,
           s.scheduled_seconds]
    if failed or not report['rows'] or n != report['rows'][-1][1] or row[0]-report['rows'][-1][0] > .45:
        report['rows'].append(row)
    if failed:
        assert mode == 'blocked' and n == previous == 5 and p.x < 3330. and held and not s.reached, row
        report['blocked'] = row
        return True
    assert not body.actor_has_tag('StandComplete'), row
    assert not set(swing).intersection(planted) and set(held) <= set(planted)
    assert len(ids) == len(held)*3 and len(held) >= 2 and body.get_editor_property('StanceValid'), row
    assert nav.get_editor_property('Pace') == 4
    assert (s.linear_impulse-s.velocity*5.).length() < .005
    assert (s.angular_impulse-s.angular_velocity*50.).length() < .005
    assert s.field_spent <= 5880.0001
    if s.suppressed:
        off = True
        assert s.field_spent == s.field_force.length() == s.field_torque.length() == 0.
        assert report.setdefault('impulse', s.field_impulse.to_tuple()) == s.field_impulse.to_tuple()
    else:
        assert not off
    assert len(s.socket_forces) == len(s.leg_limits) == 8
    for slot, (f, cap) in enumerate(zip(s.socket_forces, s.leg_limits)):
        assert f.length() <= cap+.001 <= 4910.0011 and (slot in held or f.length() == 0.)
        report['peakForce'] = max(report['peakForce'], f.length())
    assert (sum(forces, (s.field_force+s.contact_force)/4900.)-u.Vector(0, 0, 1)
            -api.drive_acceleration(body)/980.).length() < .00002
    current = {}
    for i, t in zip(ids, tips):
        digit = len(current.setdefault(i, []))
        if i in before:
            report['maxSlip'] = max(report['maxSlip'], (t-before[i][digit]).length())
        current[i].append(t)
    assert report['maxSlip'] < .01
    if n == 0 and globals().get('measure_reach'):
        for i, positions in current.items():
            if i not in before:
                report.setdefault('landings', []).append([i, [(tip-origin).to_tuple() for tip in positions]])
        change_tempo(w, s, p.x, swing)
    before = current
    if n < 0:
        report.setdefault('recovery', []).append(row)
        return False
    assert n in (previous, previous+1) and s.scheduled_seconds > 0., row
    if n != previous:
        if previous >= 0:
            assert (p-u.Vector(*points[previous])).length() < .15, row
            assert not swing and len(planted) == 4, row
            assert body.get_actor_up_vector().z*(-1 if previous in (9, 11) else 1) > .9999
            assert body.get_actor_forward_vector().x > .9999
            if previous in (2, 10, 14):
                assert planted == [1, 3, 5, 7] and all(a.z < -.999 for a in normals)
            if previous in (9, 11):
                assert all(a.y > .999 for a in normals)
            if previous in (0, 21, 22, 23, 24, 25):
                assert (s.velocity-u.Vector(20, 0, 0)).length() < .001
            else:
                assert s.velocity.length() < .001
            assert s.angular_velocity.length() < .0001
        target = nav.get_editor_property('Goal')
        assert not any(target.actor_has_tag(t) for t in ('BeholderAssist', 'BeholderEdge', 'BeholderSurface'))
        if n+1 < len(points):
            assert (target.get_actor_location()-origin-u.Vector(*points[n])).length() < .01
        else:
            assert target == finish
        report['points'].append(row)
        previous = n
    if mode in ('bare', 'field') and 'recovery' not in report:
        assert s.scheduled_seconds+.0001 >= s.elapsed-report['points'][-1][11], row
    if n == 5 and 3450. < p.x < 3800. and held and set(held) <= {1, 3, 5, 7}:
        report.setdefault('suspension', row)
    if n == 7 and not tile.get_actor_enable_collision():
        report.setdefault('dropped', row)
    if mode == 'retry' and n == 5:
        if 'hidden' not in report:
            assert 'UEDPIE_' in roof.get_path_name()
            roof.set_actor_enable_collision(False)
            report['hidden'] = row
        elif nav.get_editor_property('Result') == -4 and 'restored' not in report:
            roof.set_actor_enable_collision(True)
            report['restored'] = row
    if (mode == 'toggle' and n == 14 and p.y > 54. or mode == 'early' and n == 13 and p.x > 5910.) and 'press' not in report:
        report['press'] = row
        press(w, 'K')
    if case.endswith('view') and ((n == 1 and p.x > 2650. and not report['images']) or
                                  (n == 2 and p.z > 12. and len(report['images']) == 1)):
        image = home/(tag+('_steps.png' if n == 1 else '_ceiling.png'))
        u.SystemLibrary.execute_console_command(w, 'Shot -nosuffix filename='+image.as_posix())
        report['images'].append(image.name)
    if mode in ('toggle', 'early') and n == 16:
        assert off and 'press' in report
        return True
    if mode == 'start' and n == 3:
        return True
    if mode == 'retry' and n == 6:
        assert 'restored' in report and 'suspension' in report
        return True
    if n == len(points)-1 and p.x > 20700.:
        assert nav.get_editor_property('Active') and 'suspension' in report and 'dropped' in report
        assert report['legs'] == list(range(8))
        report.update(checkpoint=row, finish=finish.get_actor_location().to_tuple())
        return True
    return False


def tick(dt):
    global phase, body, nav, origin, start, tile, last, finish, roof
    try:
        w = editor.get_game_world()
        if phase == 'exit':
            if w or level.is_in_play_in_editor():
                return
            u.unregister_slate_post_tick_callback(handle)
            report.update(passed='error' not in report, finalPIE=False)
            (home/(tag+'.json')).write_text(json.dumps(report))
            u.EditorPythonScripting.set_keep_python_script_alive(False)
            return
        assert time.monotonic() < deadline, phase
        if phase == 'boot':
            level.editor_request_begin_play()
            phase = 'arena'
            return
        if not w or not u.GameplayStatics.get_game_state(w):
            assert phase == 'arena'
            return
        now = u.GameplayStatics.get_time_seconds(w)
        if now < 4. or now == last:
            return
        last = now
        assert now < (45000. if globals().get('measure_force_rate') else 1700.), (phase, previous, report['rows'][-1:])
        if phase == 'arena':
            if not off:
                press(w, 'K')
            phase = 'choose'
            return
        if phase == 'choose':
            press(w, 'T')
            phase, start = 'load', now
            return
        actors = u.GameplayStatics.get_all_actors_with_tag(w, 'BeholderStand')
        if phase == 'load':
            assert now-start < 30.
            if len(actors) != 2:
                return
            body, = [a for a in actors if a.actor_has_tag('BeholderWalkStand')]
            nav, = [a for a in actors if a != body]
            origin = body.get_actor_location()
            finish, = u.GameplayStatics.get_all_actors_with_tag(w, 'BeholderWalkFinish')
            assert abs(origin.x+6940.) < .01 and abs(finish.get_actor_location().x-2001457.) < .01
            meshes = u.GameplayStatics.get_all_actors_of_class(w, u.StaticMeshActor)
            tile, = [a for a in meshes if (a.get_actor_location()-origin-u.Vector(4360, -135, -110)).length() < .01]
            if mode in ('blocked', 'retry'):
                roof, = [a for a in meshes if (a.get_actor_location()-origin-u.Vector(3855, 0, 142)).length() < .01]
                if mode == 'blocked':
                    assert 'UEDPIE_' in roof.get_path_name()
                    roof.set_actor_enable_collision(False)
            phase = 'run'
        if phase == 'run':
            if not observe(w, now):
                return
            report['elapsed'] = now-start
            u.log_warning('End wishes '+case+' at '+str(body.get_actor_location()))
            press(w, 'BackSpace')
            phase = 'back'
            return
        if actors or u.GameplayStatics.get_all_actors_with_tag(w, 'BeholderWalkFinish'):
            return
        assert not case.endswith('view') or len(report['images']) == 2
        assert all((home/name).stat().st_size > 1000 for name in report['images'])
    except Exception:
        report.update(error=traceback.format_exc(), phase=phase)
    phase = 'exit'
    if level.is_in_play_in_editor():
        level.editor_request_end_play()


u.EditorPythonScripting.set_keep_python_script_alive(True)
handle = u.register_slate_post_tick_callback(tick)
