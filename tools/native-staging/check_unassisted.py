"""UE 5.9, только StrideParity: разрыв, кромки и контрольные 206 м с K и без неё."""
import json
from pathlib import Path
import time
import traceback

import unreal as u

home = Path(u.Paths.convert_relative_path_to_full(u.Paths.project_dir())).resolve()
assert home == Path(__file__).resolve().parent and (home/'StrideParity.uproject').is_file()
level = u.get_editor_subsystem(u.LevelEditorSubsystem)
editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
assert not editor.get_game_world() and not level.is_in_play_in_editor()
api = u.BeholderGaitMathLibrary
keys = dict(gap='Four', field='Four', shifted='Four', bare='Four', course='T', straight='One',
             trail='T', assisted='T', onstep='T', block='Eight', wrap='Eight', sheet='Nine', steps='Zero')
course = keys[case] == 'T'
full = case in ('trail', 'assisted')
suppressed = case not in ('field', 'assisted', 'onstep')
offset = 3200. if course else 0.
deadline = time.monotonic()+920
phase = 'boot'
last = -1.
report = dict(case=case, rows=[], beats=[], images=[], maxSlip=0., maxResidual=0., maxMoment=0., frames=0)
planted = {}
seen = set()
previous = []
held_since = None


def press(w, name):
    key = u.Key()
    key.import_text(name)
    entry = u.InputToolsetEntry()
    entry.key, entry.value = key, u.Vector(1, 0, 0)
    request = u.InputToolsetApplyInputRequest()
    request.world, request.entries = w, [entry]
    player, = [p for p in u.ObjectIterator(u.InputToolset) if not p.get_name().startswith('Default__')]
    assert player.apply_input(request)


def observe(w, now):
    global previous, planted, suppressed, held_since
    p = body.get_actor_location()
    x = p.x-origin.x
    s = api.gait_motion(body)
    ids, tips, normals, forces = api.claw_contacts(body)
    swing = list(api.swing_slots(body))
    held = set(ids)
    failed = body.actor_has_tag('StandFailed')
    if not ids and not failed and not report['frames']:
        assert now-start < 25.
        return False
    report['frames'] += 1
    if (failed or not report['rows'] or swing != previous or now-report['rows'][-1][0] > .5
            or (case == 'onstep' and 1213. < x < 1233.)):
        report['rows'].append([now, x, sorted(held), swing, s.field_spent, str(s.method), s.velocity.to_tuple()])
    assert not failed, (p, nav.get_editor_property('Result'), str(s.method))
    if course or case == 'straight':
        if 'pace' not in report:
            report.update(pace=nav.get_editor_property('Pace'),
                          multiplier=body.get_editor_property('MovementSpeedMultiplier'))
        assert report['pace'] == 4 and report['multiplier'] == 3.
    pivot = not suppressed and full and abs(x-6100.) < 2. and len(held) == 2
    assert body.get_editor_property('StanceValid') and (pivot or len(held) >= 3), (p, ids)
    assert len(ids) == 3*len(held) and len(swing) <= 2 and not held.intersection(swing)
    if case == 'onstep' and not suppressed and 'pressed' in report:
        assert s.suppressed and swing == [6] and held == {0, 2, 4} and str(s.method) == 'Walk'
        report['switched'] = [now, p.x, s.velocity.to_tuple(), s.angular_velocity.to_tuple(),
                              swing, sorted(held), str(s.method)]
        suppressed = True
    if suppressed:
        assert s.suppressed and s.field_spent == s.field_force.length() == s.field_torque.length() == 0.
        assert s.field_impulse.to_tuple() == report.setdefault('initialImpulse', s.field_impulse.to_tuple())
    else:
        assert not s.suppressed and s.field_spent < 5880.00001
    report['maxField'] = max(report.get('maxField', 0.), s.field_spent)
    assert (s.linear_impulse-s.velocity*5.).length() < .005
    assert (s.angular_impulse-s.angular_velocity*50.).length() < .005
    center = body.get_editor_property('Shell').get_world_location()
    if full:
        # Пауза перед подъёмом в покое и ожидание с ненулевым
        # импульсом — разные случаи. Поворот на месте тоже тратит время.
        moving = s.velocity.length() > .001 or s.angular_velocity.length() > .0001
        if not held_since or s.elapsed != held_since[1]:
            held_since = now, s.elapsed
        delay = now-held_since[0]
        key = 'hold' if moving else 'rest'
        if delay > report.get(key, [0.])[0]:
            report[key] = [delay, now, center.to_tuple(), s.velocity.to_tuple(), swing, s.elapsed]
        if abs(p.x-6871.27) < 8. or abs(p.x-8504.27) < 8.:
            group = report.setdefault('entries', {}).setdefault('ramp' if p.x < 7000. else 'grade', {})
            group[key] = max(delay, group.get(key, 0.))
            if delay > .2:
                assert not moving and not swing and held == {0, 2, 4, 6}, (now, p, delay, s.velocity)
    moment = (s.field_torque+s.contact_torque)/49.
    assert len(s.socket_forces) == len(s.leg_limits) == 8
    for i, (f, cap) in enumerate(zip(s.socket_forces, s.leg_limits)):
        assert f.length() <= cap+.001 <= 4910.0011 and (i in held or f.length() == 0.)
        if i in held:
            report['maxForce'] = max(report.get('maxForce', 0.), f.length())
            load = sum((v for j, v in zip(ids, forces) if j == i), u.Vector())
            assert (load*4900.-f).length() < .001
            driver = body.get_editor_property('Driver'+str(i)).get_editor_property('ChildActor')
            leg = driver.get_editor_property('Leg7ZLeg')
            frame = leg.get_editor_property('LegRoot').get_world_transform()
            moment += (frame.translation-center).cross(load)
            # Независимая проверка по опубликованной цепи, а не только по
            # пределу из того же расчёта, который распределял усилия.
            if f.length() > .001 and (not course or 3200. <= x <= 8040. or report['frames'] % 20 == 0):
                points = leg.get_editor_property('Points')
                length = leg.get_editor_property('RuntimeMaxLength')*(len(points)-1)*frame.scale3d.x
                axis = f/f.length()
                arm = max((frame.transform_location(v)-frame.translation).cross(axis).length() for v in points)
                assert f.length() <= 4910.*max(0., 1.-arm/length)+.01
                report['chainChecks'] = report.get('chainChecks', 0)+1
    report['maxMoment'] = max(report['maxMoment'], (moment-api.drive_moment(body)).length())
    assert report['maxMoment'] < .001
    load = u.Vector(0, 0, 1)+api.drive_acceleration(body)/980.
    residual = (sum(forces, (s.field_force+s.contact_force)/4900.)-load).length()
    report['maxResidual'] = max(report['maxResidual'], residual)
    assert residual < .00002
    current = {}
    for i, t in zip(ids, tips):
        digit = len(current.setdefault(i, []))
        if i in planted:
            report['maxSlip'] = max(report['maxSlip'], (t-planted[i][digit]).length())
        current[i].append(t)
    assert all(len(row) == 3 for row in current.values()) and report['maxSlip'] < .01
    planted = current
    if full:
        # Отмечаем именно принятые опоры. На ребре координата X сама
        # по себе не различает верхнюю и нижнюю стороны препятствия.
        times = report.setdefault('times', {})
        if 'loss' in report and 'replant' not in times and 0 in held:
            assert held == {0, 2, 4, 6}
            for t in current[0]:
                inside = 4300. < t.x-origin.x < 4420. and t.y < origin.y
                assert abs(t.z-origin.z+(115. if inside else 105.)) < .1
            times['replant'] = now-start
        if abs(x-5300.) < 2. and p.z < origin.z-519. and held == {1, 3, 5, 7}:
            assert all(n.z < -.999 for n in normals)
            times.setdefault('block', now-start)
        if abs(x-6100.) < 2. and p.z < origin.z-233. and held == {1, 3, 5, 7}:
            assert all(n.z < -.999 for n in normals)
            times.setdefault('sheet', now-start)
        if 7419. < x < 7421. and p.z > origin.z+179.:
            times.setdefault('summit', now-start)
        if x >= 9600.:
            times.setdefault('road', now-start)
        if 7000. < p.x < 8400.:
            report['rampRise'] = max(report.get('rampRise', 0.), center.z-origin.z)
            pitch = abs(body.get_actor_rotation().pitch)
            report['rampPitch'] = max(report.get('rampPitch', 0.), pitch)
            if len(held) == 3 and any(n.z < .98 for n in normals):
                report['rampTripods'] = report.get('rampTripods', 0)+1
        if 11000. < p.x < 13200. and len(held) == 3:
            span = max(t.z for t in tips)-min(t.z for t in tips)
            report['unevenSpan'] = max(report.get('unevenSpan', 0.), span)
            report['unevenRoll'] = max(report.get('unevenRoll', 0.), abs(body.get_actor_rotation().roll))
            if span > 75.:
                report['unevenTripods'] = report.get('unevenTripods', 0)+1
    if swing and swing != previous:
        rescue = (full and 'loss' not in report and 4480. < x < 4540. and swing == [0] and
                  held == {2, 4, 6} and not tile.get_actor_enable_collision())
        if not rescue:
            assert not set(swing).intersection(report.get('lastBeat', [])), (p, swing, report['beats'][-3:])
            report['lastBeat'] = swing
        else:
            report.setdefault('loss', x)
        report['beats'].append([x, swing])
        if len(swing) == 2:
            assert len(held) == (2 if pivot else 4)
            report['pairs'] = report.get('pairs', 0)+1
    previous = swing
    done = body.actor_has_tag('StandComplete')
    if case in ('block', 'wrap', 'sheet', 'steps'):
        height = p.z-origin.z
        report['rise'] = max(report.get('rise', 0.), height)
        report['descent'] = min(report.get('descent', 0.), height)
        seen.update(held)
        if not done:
            return False
        assert (p-origin).length() < .11 and report['beats']
        if case == 'steps':
            assert report['rise'] > 104.
        elif case == 'wrap':
            assert report['descent'] < -519. and seen == set(range(8))
        else:
            assert report['descent'] < -233.
    elif case == 'onstep':
        # Участок прежнего отказа: переключить поле после отрыва лапы 6.
        # Отдельно измеряем время игры и фактически проинтегрированные интервалы.
        assert abs(origin.x+6940.) < .01
        if not suppressed and x >= 1216.95:
            assert x < 1219. and swing == [6] and s.velocity.x > 72. and s.field_spent > 0.
            report['pressed'] = [now, p.x, s.velocity.to_tuple(), s.angular_velocity.to_tuple(),
                                 swing, sorted(held), s.field_spent]
            press(w, 'K')
        if suppressed and 'stopped' not in report:
            samples = report.setdefault('coast', [])
            samples.append([now, s.elapsed, center.x, s.velocity.x, swing, sorted(held)])
            assert s.velocity.x >= -.001 and (len(samples) < 2 or center.x >= samples[-2][2]-.001)
            assert now-samples[0][0] < .5
            if len(samples) > 1:
                before = samples[-2]
                step = s.elapsed-before[1]
                assert -.00001 <= step < .05 and s.velocity.x <= before[3]+.001
                assert s.velocity.x*step-.001 <= center.x-before[2] <= before[3]*step+.001
            if not swing:
                assert held == {0, 2, 4, 6}
                report.setdefault('touchdown', now)
                if s.velocity.length() < .001 and s.angular_velocity.length() < .0001:
                    report['stopped'] = now
        if x < 2010.:
            return False
        assert suppressed and report['touchdown'] < report['stopped'] and nav.get_editor_property('Active') and not done
        samples = report['coast']
        advance = next(r for r in samples if r[2]-samples[0][2] > .001)
        report['firstAdvance'] = advance[0]-samples[0][0]
        assert report['firstAdvance'] < .035 and advance[4] == [6]
        assert all(c[1] > a[1] for a, c in zip(samples, samples[3:]))
        report.update(arrival=x, elapsed=now-start, fieldImpulse=s.field_impulse.to_tuple())
        return True
    elif case == 'straight':
        if not done:
            return False
        assert abs(x-2000.) < .11
    else:
        dx = x-offset
        if -.01 <= dx <= 900.01:
            seen.update(held)
            report['peakSupports'] = max(report.get('peakSupports', 0), len(held))
            assert all(abs(t.x-origin.x-offset-435.) >= 304.99 for t in tips if t.z < origin.z)
            if held.intersection({0, 2, 4, 6}) and held.intersection({1, 3, 5, 7}):
                report.setdefault('mixed', [dx, dx])[1] = dx
            if 130. < dx < 740. and held <= {1, 3, 5, 7} and not set(swing).intersection({0, 2, 4, 6}):
                assert all(n.z < -.999 for n in normals)
                for i in (0, 2, 4, 6):
                    leg = body.get_editor_property('Driver'+str(i)).get_editor_property('ChildActor').get_editor_property('Leg7ZLeg')
                    assert all(t == u.Vector() for t in leg.get_editor_property('Points'))
                report.setdefault('hanging', [dx, dx])[1] = dx
            if render and ((not report['images'] and 'mixed' in report)
                           or (len(report['images']) == 1 and 410. < dx < 500.)
                           or (len(report['images']) == 2 and dx > 750.)):
                image = home/(tag+'_'+str(len(report['images']))+'.png')
                u.SystemLibrary.execute_console_command(w, 'Shot -nosuffix filename='+image.as_posix())
                report['images'].append(image.name)
        if not (dx >= 899.999 if course else done):
            return False
        if 'bridge' not in report:
            if swing or s.velocity.length() >= .001:
                assert dx < 900.11
                return False
            assert abs(dx-900.) < .11 and seen == set(range(8))
            assert report['mixed'][0] < 200. and report['mixed'][1] > 700.
            assert report['hanging'][1]-report['hanging'][0] > 200.
            assert held == {0, 2, 4, 6} and all(n.z > .999 for n in normals)
            report.update(bridge=now-start, bridgeContacts=sorted(held))
        if full:
            # Метка 206 м на 20-километровой дороге — проходная.
            # Не передвигаем реальную цель и не требуем торможения здесь.
            assert not done
            if x < 20600.:
                return False
            assert 'loss' in report and x < 20620. and nav.get_editor_property('Active')
            assert nav.get_editor_property('Pace') == report['pace']
            assert list(times) == ['replant', 'block', 'sheet', 'summit', 'road'], times
            assert report['rampRise'] > 100. and report['rampTripods'] > 0
            assert report['unevenTripods'] > 0 and report['unevenSpan'] > 75.
            assert set(report['entries']) == {'ramp', 'grade'}
            assert nav.get_editor_property('Goal') == finish_actor and abs(finish_actor.get_actor_location().x-2001457.) < .01
            assert held <= {0, 2, 4, 6} and all(n.z > .999 for n in normals)
            report.update(arrival=x, elapsed=now-start, checkpointContacts=sorted(held), used=sorted(seen),
                          finish=finish_actor.get_actor_location().x, fieldImpulse=s.field_impulse.to_tuple())
            return True
    assert held == {0, 2, 4, 6} and all(n.z > .999 for n in normals)
    assert not swing and s.velocity.length() < .001, (p, swing, s.velocity)
    if not course:
        assert nav.get_editor_property('Result') == 2
    report.update(arrival=x, elapsed=now-start, finalContacts=sorted(held), used=sorted(seen))
    return True


def tick(dt):
    global phase, last, body, nav, arena, origin, start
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
        if now < .5 or now == last:
            return
        last = now
        assert now < 1100., phase
        if phase == 'arena':
            arena, = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.Actor)
                      if a.get_actor_label() == 'Beholder_Gait_Demo']
            if not arena.get_editor_property('StanceValid') or arena.get_editor_property('GaitActive'):
                return
            if not suppressed:
                press(w, 'K')
            phase = 'choose'
            return
        actors = u.GameplayStatics.get_all_actors_with_tag(w, 'BeholderStand')
        if phase == 'choose':
            assert api.gait_motion(arena).suppressed == suppressed
            press(w, keys[case])
            phase, start = 'load', now
            return
        if phase == 'load':
            assert now-start < 25.
            if len(actors) != 2:
                return
            body, = [a for a in actors if a.get_class() == arena.get_class()]
            nav, = [a for a in actors if a != body]
            origin = body.get_actor_location()
            assert 'UEDPIE_' in body.get_path_name()
            if case == 'wrap':
                # Два последовательных внешних угла с переходом на нижнюю
                # грань. У обычного стенда 8 обратный путь начинается на стене.
                assert now-start < .6
                block, = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.StaticMeshActor)
                          if (a.get_actor_location()-origin-u.Vector(-295, 0, -275)).length() < .01]
                goal, = u.GameplayStatics.get_all_actors_with_tag(w, 'BeholderEdge')
                assert all(a.get_world() == w and 'UEDPIE_' in a.get_path_name() for a in (block, goal))
                block.set_actor_scale3d(u.Vector(8, 5.4, 3.1))
                block.set_actor_location(origin+u.Vector(0, -115, -260), False, False)
                goal.set_actor_location_and_rotation(origin-u.Vector(0, 0, 520),
                                                     u.Rotator(pitch=180.), False, False)
            if full:
                global tile, finish_actor
                finish_actor, = u.GameplayStatics.get_all_actors_with_tag(w, 'BeholderWalkFinish')
                assert abs(finish_actor.get_actor_location().x-2001457.) < .01
                assert abs(origin.x+6940.) < .01
                tile, = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.StaticMeshActor)
                         if abs(a.get_actor_location().x-origin.x-4360.) < .01
                         and abs(a.get_actor_location().z-origin.z+110.) < .01 and a.get_actor_location().y < origin.y]
            if case in ('shifted', 'bare'):
                roof, = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.StaticMeshActor)
                         if (a.get_actor_location()-origin-u.Vector(450, 0, 142)).length() < .01]
                if case == 'bare':
                    roof.set_actor_enable_collision(False)
                else:
                    roof.set_actor_location(roof.get_actor_location()+u.Vector(0, 0, 12), False, False)
            phase = 'walk'
        if phase == 'walk':
            if case == 'bare' and body.actor_has_tag('StandFailed'):
                assert body.get_actor_location().x-origin.x < 130.
                assert body.get_editor_property('StanceValid') and api.gait_motion(body).suppressed
                report['refused'] = True
            elif not observe(w, now):
                return
            # В stdout изолированного UE обычный уровень Log отфильтрован.
            u.log_warning('Checked stand; returning to arena: '+case+' at '+str(body.get_actor_location()))
            press(w, 'BackSpace')
            phase = 'back'
            return
        assert phase == 'back'
        if actors:
            return
        assert api.gait_motion(arena).suppressed == suppressed
        assert not render or len(report['images']) == 3
        assert all((home/name).stat().st_size > 1000 for name in report['images'])
    except Exception:
        report.update(error=traceback.format_exc(), phase=phase)
    phase = 'exit'
    if level.is_in_play_in_editor():
        level.editor_request_end_play()


u.EditorPythonScripting.set_keep_python_script_alive(True)
handle = u.register_slate_post_tick_callback(tick)
