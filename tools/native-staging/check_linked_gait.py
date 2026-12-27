"""Масса и отдача на самом BP_BeholderEight, отдельный проект StrideParity."""
import json
import math
import time
import traceback
from pathlib import Path

import unreal as u


home = Path(u.Paths.convert_relative_path_to_full(u.Paths.project_dir())).resolve()
assert home == Path(__file__).resolve().parent and (home/'StrideParity.uproject').is_file()
editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
level = u.get_editor_subsystem(u.LevelEditorSubsystem)
assert not editor.get_game_world() and not level.is_in_play_in_editor()
api = u.BeholderGaitMathLibrary
vary = case == 'jitter'
report = dict(case=case, rows=[], slip=0., rate=0., swings=0, recoil=0., headSpeed=0., frames=0,
               coupled=0, images=[], fieldPeak=0., repeats=0, worstDelay=0., stalled={}, tension=0.)
if vary:
    case = 'stepcut'
request_on_pair = case == 'hangstep'
if request_on_pair:
    case = 'hang'
after_impact = case == 'sustain'
short_forecast = case == 'drift'
remove_planes = case == 'release'
live_field = case == 'thrust'
rest_cut = case == 'restcut'
idle_loss = case == 'idleloss'
trail_catch = case == 'trailcatch'
standup = case in ('getup', 'inverted', 'sideways', 'leanfall', 'limping', 'faultleg', 'returnfall',
                   'latefield', 'midfall', 'getupview', 'fallbackfall', 'unreachable', 'obstruct', 'jam', 'openfall')
if standup:
    case = 'impact'
gap_fault = case in ('gaprecover', 'gappair', 'gapthree', 'gapdamp')
vines = case.startswith('vine')
bridge = vines or gap_fault or case in ('gap', 'gapfield', 'gapvary', 'gaprest', 'gapview', 'gapcut', 'gapstart', 'gapfast')
if bridge:
    case = 'gapfield' if case in ('gapfield', 'gapcut', 'gapfast', 'gapdamp', 'vinefield', 'vinecut') else 'gap'
if trail_catch:
    case = 'course'
if idle_loss:
    case = 'surface'
if rest_cut:
    case = 'choice'
if live_field:
    case = 'fly'
if remove_planes:
    case = 'wedge'
forced = case in ('freefall', 'livepair', 'livecatch', 'sustain', 'wedge')
if short_forecast:
    case = 'impact'
if forced and case != 'wedge':
    case = {'freefall': 'impact', 'sustain': 'impact', 'livepair': 'hang', 'livecatch': 'drop'}[case]
phase = 'boot'
last = -1.
previous = {}
up = u.Vector(0, 0, 1)
zero = u.Vector()
full_course = case in ('course', 'bare') and not trail_catch
# На маршруте без поля до 96 000 кадров с чтением всех восьми кистей.
deadline = time.monotonic()+(2400 if case == 'bare' else 1350 if full_course else 635)


def press(w, name):
    entry = u.InputToolsetEntry()
    key = u.Key()
    key.import_text(name)
    entry.key, entry.value = key, u.Vector(1, 0, 0)
    request = u.InputToolsetApplyInputRequest()
    request.world, request.entries = w, [entry]
    player, = [p for p in u.ObjectIterator(u.InputToolset) if not p.get_name().startswith('Default__')]
    assert player.apply_input(request)


def toggle(w):
    press(w, 'K')


def handover(a, b):
    assert a.elapsed == b.elapsed and a.velocity == b.velocity and a.angular_velocity == b.angular_velocity
    assert a.linear_impulse == b.linear_impulse and a.angular_impulse == b.angular_impulse
    for field in ('hand_velocities', 'socket_forces', 'planted_slots'):
        assert list(getattr(a, field)) == list(getattr(b, field)), field


def forecasts(w, enabled):
    u.SystemLibrary.execute_console_command(w, 'beholder.TestNoForecast '+str(int(not enabled)))


def capture(w, row):
    path = home/(tag+'_'+str(len(report['images']))+'.png')
    report['images'].append(path.name)
    report.setdefault('shots', []).append(row)
    u.SystemLibrary.execute_console_command(w, 'Shot -nosuffix filename='+path.as_posix())


def shaft_obstacle(w, slot):
    # Препятствие сбоку от средней части нагруженной лапы. Появляется
    # после выбора движения, не перекрывая ни один из трёх кончиков.
    leg = mounts[slot].get_owner()
    frame = leg.get_editor_property('LegRoot').get_world_transform()
    point = frame.transform_location(leg.get_editor_property('Points')[20])
    ray = point-body.get_actor_location()
    side = u.Vector(-ray.y, ray.x, 0.)
    side /= side.length()
    return point, side


def block(w, point, side):
    actors = u.GameplayStatics.get_all_actors_of_class
    prior = set(actors(w, u.StaticMeshActor))
    u.SystemLibrary.execute_console_command(w, 'summon /Script/Engine.StaticMeshActor',
                                            u.GameplayStatics.get_player_controller(w, 0))
    cube, = set(actors(w, u.StaticMeshActor))-prior
    assert cube.get_world() == w and 'UEDPIE_' in cube.get_path_name()
    mesh = cube.static_mesh_component
    mesh.set_mobility(u.ComponentMobility.MOVABLE)
    mesh.set_static_mesh(u.load_asset('/Engine/BasicShapes/Cube'))
    cube.set_actor_scale3d(u.Vector(.04, .04, .04))
    cube.set_actor_location_and_rotation(point+side*11., side.rotator(), False, True)
    mesh.set_collision_profile_name('BlockAllDynamic')
    report['block'] = cube.get_actor_location().to_tuple()
    return cube


def trough(w, center):
    # Два разных объекта с симметричными наклонными гранями. Строим
    # под уже взлетевшим шаром, вдали от пола и от исходных захватов.
    planes = []
    for pitch in (-15., 15.):
        actors = u.GameplayStatics.get_all_actors_of_class
        prior = set(actors(w, u.StaticMeshActor))
        u.SystemLibrary.execute_console_command(w, 'summon /Script/Engine.StaticMeshActor',
                                                u.GameplayStatics.get_player_controller(w, 0))
        cube, = set(actors(w, u.StaticMeshActor))-prior
        assert cube.get_world() == w and 'UEDPIE_' in cube.get_path_name()
        mesh = cube.static_mesh_component
        mesh.set_mobility(u.ComponentMobility.MOVABLE)
        mesh.set_static_mesh(u.load_asset('/Engine/BasicShapes/Cube'))
        mesh.set_collision_profile_name('BlockAllDynamic')
        cube.set_actor_scale3d(u.Vector(2.4, 2.4, .1))
        cube.set_actor_location_and_rotation(center-up*160., u.Rotator(pitch=pitch), False, True)
        normal = cube.get_actor_up_vector()
        cube.set_actor_location(center-up*100.-normal*55., False, True)
        assert not api.knows_support(body, cube)
        planes.append((cube, normal, cube.get_actor_location()+normal*5.))
    return planes


def sample(body, s):
    global previous
    x = body.get_editor_property('Shell').get_world_location()
    slots, contacts, _, forces = api.claw_contacts(body)
    current = {}
    for i, tip in zip(slots, contacts):
        if case == 'carrier':
            tip -= deck.get_actor_location()
        n = len(current.setdefault(i, []))
        if i in previous:
            report['slip'] = max(report['slip'], (tip-previous[i][n]).length())
        current[i].append(tip)
    previous = current
    assert report['slip'] < .01
    assert s.field_spent <= 6820.80001
    report['fieldPeak'] = max(report['fieldPeak'], s.field_spent)
    if s.suppressed:
        assert s.field_spent == 0. and s.field_torque.length() == 0.
    assert s.coupled_hands, (phase, s.elapsed, s.method)
    report['coupled'] += 1
    center = x*500.
    velocity = s.velocity*500.
    acceleration = api.drive_acceleration(body)
    body_force = s.field_force+s.contact_force
    for i in range(8):
        h = mounts[i].get_world_location()
        center += h*10.
        velocity += s.hand_velocities[i]*10.
        f = s.socket_forces[i]
        report['tension'] = max(report['tension'], s.tension_impulses[i])
        body_force += f+s.seat_forces[i]+s.tether_forces[i]
        assert f.length() <= s.leg_limits[i]+.001, (i, f, s.leg_limits[i])
        reaction = sum((a*5684. for k, a in zip(slots, forces) if k == i), zero)
        assert (reaction-s.support_forces[i]).length() < .001
        if i not in s.planted_slots:
            assert not reaction.length()
            report['headSpeed'] = max(report['headSpeed'], s.hand_velocities[i].length())
            report['recoil'] = max(report['recoil'], (f+up*98.).length())
    assert (center/580.-s.system_center).length() < .001
    assert (velocity/580.-s.system_velocity).length() < .001
    assert (body_force-up*4900.-acceleration*5.).length() < .01, (body_force, acceleration)


def swing_frame(w, s, row):
    """Отличать перенос на двух захватах от случайного провала числа контактов."""
    point, velocity = row[2:4]
    swing, held = row[7:9]
    assert s.coupled_hands and not report['repeats'] and velocity[0] >= -.001, row
    arcs = report.setdefault('arcs', [])
    if not swing:
        assert set(held) == {1, 3, 5, 7}
        if arcs and 'caught' not in arcs[-1]:
            a = arcs[-1]
            a['caught'] = row
            assert all(s.hand_velocities[i].length() < .001 and s.support_forces[i].length() < .001
                       for i in a['moving']), row
            assert a['minZ'] < -10. and a['down'] and a['up'] and a['peak'] > velocity[0]+5.
            assert a['first'][2][0]+25. < point[0] and velocity[0] > 1.
        report['relay'] = row
        report['loads'] = [v.length() for v in s.support_forces]
        return
    assert len(held) == len(swing) == 2 and set(held+swing) == {1, 3, 5, 7}
    assert len(previous) == 2 and all(len(previous[i]) == 3 for i in held)
    assert velocity[0] > 1. and all(s.support_forces[i].z > 0. for i in held)
    if not arcs or 'caught' in arcs[-1]:
        if arcs:
            assert set(arcs[-1]['moving']) == set(held)
        assert max(report['loads'][i] for i in swing) < .001
        arcs.append(dict(first=row, released=report['relay'], moving=swing, minZ=0., peak=0.,
                         samples=0, down=False, up=False, length=[], grips={i: mounts[i].get_world_location().to_tuple()
                                                                        for i in held}))
    a = arcs[-1]
    assert a['moving'] == swing
    # Независимая проверка момента на шаре. У свободного навершия
    # дополнительная пара переносит точку приложения из гнезда в кисть.
    center = body.get_editor_property('Shell').get_world_location()
    moment = s.field_torque
    spans = []
    for i in range(8):
        at = mounts[i].get_world_location()
        if i in held:
            socket = roots[i].get_world_location()
            spans.append((at-socket).length())
            at = socket
        moment += (at-center).cross(s.socket_forces[i]+s.seat_forces[i]+s.tether_forces[i])*.01
    error = (moment-api.drive_moment(body)*56.84).length()
    assert error < .01, (row, moment, error)
    a['momentError'] = max(a.get('momentError', 0.), error)
    for i in held:
        assert (mounts[i].get_world_location()-u.Vector(*a['grips'][i])).length() < .001
        a['maxLoad'] = max(a.get('maxLoad', 0.), s.support_forces[i].length())
    a['samples'] += 1
    a['peak'] = max(a['peak'], velocity[0])
    a['minZ'] = min(a['minZ'], point[2])
    a['down'] |= velocity[2] < -2.
    a['up'] |= velocity[2] > 2.
    a['length'].append(sum(spans)*.5)
    if report['case'] == 'vinecut' and 'cut' not in report and point[2] < -12.:
        assert not s.suppressed and api.suppress_telekinesis(body, True)
        handover(s, api.gait_motion(body))
        report['cut'] = row
    if report['case'] == 'vinewish' and 'refusedStep' not in report and point[2] < -12.:
        step = u.BeholderMotionGoal()
        step.center, step.seconds = body.get_actor_location()+u.Vector(0., 120., 0.), 1.
        assert not api.request_gait_motion(body, [step])
        handover(s, api.gait_motion(body))
        report['refusedStep'] = row
    if report['case'] == 'vineredirect' and 'redirect' not in report and point[2] < -12.:
        # Остановиться после первого перехвата и отклониться от маршрута
        # на прежних четырёх зацепах. Новый запрос приходит на двух.
        step = u.BeholderMotionGoal()
        step.center, step.seconds = origin+u.Vector(point[0]+45., 5., 0.), 6.
        assert api.request_gait_motion(body, [step]), row
        changed = api.gait_motion(body)
        handover(s, changed)
        assert changed.selected_goal == 0 and not changed.reached
        report['redirect'], report['target'] = row, (step.center-origin).to_tuple()
    if report['case'] == 'vineview':
        n = len(report['images'])
        if n < 8 and len(arcs) == 2+n//4:
            if (point[2] > -4. and velocity[2] < 0., point[2] < -10.,
                velocity[2] > 1., point[2] > -4. and velocity[2] > 0.)[n % 4]:
                capture(w, row)


def observe(w, now):
    global phase, body, origin, mounts, mark, before, previous, last_swing, old, last_change, deck, deck_start
    global eye, aiming, target, navigator, planes, roots
    if phase == 'arena':
        body, = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.Actor)
                 if a.get_actor_label() == 'Beholder_Gait_Demo']
        if not body.get_editor_property('StanceValid') or body.get_editor_property('GaitActive'):
            assert now < 40., (body.get_editor_property('GaitResult'), api.gait_motion(body).elapsed)
            return False
        s = api.gait_motion(body)
        report['stance'] = [s.suppressed, s.coupled_hands, [a.z for a in s.support_forces], [a.z for a in s.socket_forces]]
        assert s.suppressed and s.coupled_hands
        for i in range(8):
            assert abs(s.support_forces[i].z-(0. if i%2 else 1421.)) < .01
            assert abs(s.socket_forces[i].z-(-98. if i%2 else 1323.)) < .01
        origin = body.get_actor_location()
        if case == 'impact':
            # Высота корпуса на арене зависит от исходной расстановки.
            # Уровень пола измеряем по двенадцати опорным кончикам до взлёта.
            _, tips, _, _ = api.claw_contacts(body)
            assert len(tips) == 12 and max(t.z for t in tips)-min(t.z for t in tips) < .01
            report['floor'] = max(t.z for t in tips)
            report['startHeight'] = body.get_editor_property('Shell').get_world_location().z-report['floor']
            if report['case'] == 'getupview':
                cam, = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.CameraActor)
                        if a.get_actor_label() == 'Beholder_Gait_Camera']
                assert 'UEDPIE_' in cam.get_path_name()
                # Все четыре кисти должны попасть над нижней панелью и
                # остаться в кадре при подъёме центра с 50 до 105 см.
                eye = u.Vector(128., -490., 120.)
                focus = origin-up*(report['startHeight']-16.)
                cam.set_actor_location_and_rotation(focus+eye, (-eye).rotator(), False, True)
                cam.camera_component.set_field_of_view(61.)
                u.GameplayStatics.get_player_controller(w, 0).set_view_target_with_blend(cam)
        if case in ('choice', 'redirect'):
            assert api.suppress_telekinesis(body, case == 'redirect')
            goal = u.BeholderMotionGoal()
            goal.center, goal.seconds = origin+u.Vector(110. if case == 'redirect' else 24., 0., 0.), 1.
            goal.stealth = True
            bad = u.BeholderMotionGoal()
            bad.center, bad.seconds, bad.priority = origin+up*50000., .1, 5
            before = api.gait_motion(body)
            assert api.request_gait_motion(body, [bad, goal])
            chosen = api.gait_motion(body)
            handover(before, chosen)
            assert chosen.selected_goal == 1 and str(chosen.method) in ('Walk', 'Stance')
            report['chosen'] = [str(chosen.method), chosen.scheduled_seconds]
            phase, mark = 'order', now
        elif case == 'role':
            # Только копия в PIE. Дать верхней лапе реальную задачу до взлёта.
            assert api.suppress_telekinesis(body, False)
            eye = api.eye_control(body)
            aiming = body.get_editor_property('Driver1').get_editor_property('ChildActor')
            root = aiming.get_editor_property('Leg7ZLeg').get_editor_property('LegRoot')
            target = next(a for a in u.GameplayStatics.get_all_actors_of_class(w, u.TargetPoint)
                          if 'UEDPIE_' in a.get_path_name() and a.get_world() == w)
            pos = root.get_world_transform().transform_location(u.Vector(550, 0, 0))
            target.set_actor_location_and_rotation(pos, root.get_world_rotation(), False, False)
            assert body.call_method('AimLimb', (1, target, 2.))
            phase = 'aim'
            return False
        elif case in ('fly', 'cut', 'impact', 'wedge'):
            assert api.suppress_telekinesis(body, False)
            goal = u.BeholderMotionGoal()
            goal.center, goal.seconds = origin+up*155., .1
            assert api.request_gait_motion(body, [goal])
            phase = 'rise'
        else:
            if case in ('edge', 'field', 'stepcut', 'ceiling', 'rimcut', 'hang', 'course', 'roll', 'carrier', 'gapfield'):
                toggle(w)
                phase = 'enable'
                return False
            stand = {'gap': 8, 'road': 11, 'bare': 11, 'surface': 11, 'bareedge': 13, 'loss': 9, 'steps': 6, 'trip': 15, 'split': 16, 'drop': 17,
                     'shove': 18, 'view': 5, 'walk': 5, 'rate': 5, 'noticeview': 6, 'barrier': 5, 'corner': 5}[case]
            if vines:
                press(w, 'L')
            else:
                u.SystemLibrary.execute_console_command(w, 'beholder.Stand '+str(stand))
            phase = 'load'
            return False
    if phase == 'aim':
        assert now < 55.
        if aiming.get_editor_property('Leg7ZRunning'):
            return False
        ray = eye.read_eye(1)
        assert ray.extended
        target.set_actor_location(ray.origin+ray.axis*210., False, False)
        eye.set_antimagic(False, body.get_actor_location(), ray.axis)
        assert eye.observe(1, [target])
        phase = 'beam'
        return False
    if phase == 'beam':
        assert now < 60.
        if not eye.read_eye(1).visible:
            return False
        assert eye.charge_beam(1, 2., .4) and eye.charging_count() == 1
        goal = u.BeholderMotionGoal()
        goal.center, goal.seconds = origin+up*80., 1.
        before = api.gait_motion(body)
        assert api.request_gait_motion(body, [goal])
        after = api.gait_motion(body)
        assert str(after.method) == 'Levitate' and not eye.charging_count()
        assert after.velocity == before.velocity and after.angular_velocity == before.angular_velocity
        report['released'] = now
        phase = 'withdraw'
    if phase == 'withdraw':
        assert now < 90. and not eye.charging_count() and not eye.read_eye(1).shots
        report['frames'] += 1
        state = api.gait_motion(body)
        if not state.reached:
            return False
        assert not eye.read_eye(1).extended and (body.get_actor_location()-origin-up*80.).length() < .001
        report['arrived'] = now
        return True
    if phase == 'enable':
        assert not api.gait_motion(body).suppressed
        stand = {'gapfield': 8, 'edge': 13, 'rimcut': 13, 'field': 5, 'ceiling': 7, 'course': 11,
                 'roll': 10, 'carrier': 5, 'hang': 13, 'stepcut': 5}[case]
        u.SystemLibrary.execute_console_command(w, 'beholder.Stand '+str(22 if vines else stand))
        phase = 'load'
        return False
    if phase == 'load':
        actors = u.GameplayStatics.get_all_actors_with_tag(w, 'BeholderStand')
        if len(actors) != 2:
            assert now < 50.
            return False
        body, = [a for a in actors if a.get_class().get_name() == 'BP_BeholderEight_C']
        origin = body.get_actor_location()
        if vines and report['case'] in ('vineweak', 'vineblock', 'vineloss', 'vineshift'):
            roof, = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.StaticMeshActor)
                     if (a.get_actor_location()-origin-u.Vector(750., 0., 142.)).length() < .1]
            assert 'UEDPIE_' in roof.get_path_name() and roof.get_world() == w and api.knows_support(body, roof)
            if report['case'] == 'vineweak':
                roof.static_mesh_component.set_editor_property('component_tags',
                    ['BeholderPierce=3', 'BeholderStrengthN=2890'])
            if report['case'] == 'vineblock':
                # Лишить одного из двух передних рядов подхода снизу.
                obstacle = block(w, origin+u.Vector(700., 0., 122.), up)
                obstacle.set_actor_rotation(u.Rotator(), False)
                obstacle.set_actor_scale3d(u.Vector(1., 1.22, .19))
                obstacle.set_actor_location(origin+u.Vector(700., 0., 123.), False, True)
            if report['case'] == 'vineshift':
                assert roof.set_actor_location(roof.get_actor_location()+up*14., False, True)
            if report['case'] == 'vineloss':
                deck = roof
        if case == 'surface':
            finish, = u.GameplayStatics.get_all_actors_with_tag(w, 'BeholderWalkFinish')
            assert 'UEDPIE_' in finish.get_path_name() and finish.get_world() == w
            finish.static_mesh_component.set_mobility(u.ComponentMobility.MOVABLE)
            finish.set_actor_enable_collision(False)
            finish.set_editor_property('tags', list(finish.get_editor_property('tags'))+['BeholderShortTrail'])
            finish.set_actor_location(origin+u.Vector(48., 0., 0.), False, True)
            assert (finish.get_actor_location()-origin-u.Vector(48., 0., 0.)).length() < .01
        if case in ('corner', 'stepcut'):
            navigator, = [a for a in actors if a != body]
            target, = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.TargetPoint)
                       if (a.get_actor_location()-origin-u.Vector(2000, 0, 0)).length() < .1]
            assert 'UEDPIE_' in target.get_path_name() and navigator.get_world() == w
            # Теперь вся открытая прямая проходится без затрат поля.
            # Оставить короткую цель для проверки отключения под нагрузкой.
            distance = 20. if case == 'corner' else 154.
            target.set_actor_location(origin+u.Vector(distance, 0., 0.), False, True)
            report['target'] = (target.get_actor_location()-origin).to_tuple()
        if case == 'barrier':
            # Перекрыть полосу целиком перед дальней целью на 20 м.
            wall, = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.StaticMeshActor)
                     if (a.get_actor_location()-origin-u.Vector(0, 424, 0)).length() < .1]
            assert 'UEDPIE_' in wall.get_path_name() and wall.get_world() == w
            wall.set_actor_scale3d(u.Vector(.4, 15., 15.))
            wall.set_actor_location(origin+u.Vector(164., 0., 0.), False, True)
            wall.static_mesh_component.set_collision_profile_name('BlockAll')
            report['wall'] = (wall.get_actor_location()-origin).to_tuple()
        if case == 'noticeview':
            # Первый реальный контакт, а не зондирование будущей ступени.
            deck, = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.StaticMeshActor)
                     if (a.get_actor_location()-origin-u.Vector(300, 0, -103)).length() < .1]
            assert 'UEDPIE_' in deck.get_path_name() and not api.knows_support(body, deck)
            deck.static_mesh_component.set_editor_property('component_tags', ['BeholderStrengthN=25000'])
        if case == 'carrier':
            assert 'UEDPIE_' in body.get_path_name()
            deck, = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.StaticMeshActor)
                     if (a.get_actor_location()-origin).length() < 1200 and a.get_actor_enable_collision()
                     and a.static_mesh_component.get_collision_enabled() != u.CollisionEnabled.NO_COLLISION]
            deck_start = deck.get_actor_location()
            deck.static_mesh_component.set_editor_property('component_tags', ['BeholderCarrier'])
            goal, = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.TargetPoint)
                     if (a.get_actor_location()-origin).length() < 2100]
            goal.set_actor_location(origin+u.Vector(140, 0, 0), False, True)
            goal.set_editor_property('tags', [])
        phase = 'start'
    if case == 'barrier':
        assert now < 180. and not body.actor_has_tag('StandComplete')
        assert body.get_actor_location().x-origin.x < 94.
        if body.actor_has_tag('StandFailed'):
            held = api.gait_motion(body)
            assert held.suppressed and len(held.planted_slots) == 4 and held.velocity.length() < .001
            report['blocked'] = [now, held.elapsed, (body.get_actor_location()-origin).to_tuple()]
            return True
    if phase == 'start':
        assert not body.actor_has_tag('StandFailed'), (now, body.get_editor_property('GaitResult'))
        rolling = case == 'roll' and len(api.gait_motion(body).planted_slots) == 4
        if not rolling and not body.get_editor_property('StanceValid'):
            assert now < (200. if case == 'roll' else 55.)
            return False
        phase = 'run'
    s = api.gait_motion(body)
    if not report['frames']:
        legs = [body.get_editor_property('Driver'+str(i)).get_editor_property('ChildActor')
                .get_editor_property('Leg7ZLeg') for i in range(8)]
        mounts = [leg.get_editor_property('HeadMount') for leg in legs]
        roots = [leg.get_editor_property('LegRoot') for leg in legs]
        last_swing = []
        old = None
        last_change = now
    report['frames'] += 1
    p = body.get_actor_location()-origin
    swing = list(api.swing_slots(body))
    if swing and swing != last_swing:
        report['swings'] += 1
    row = [now, s.elapsed, p.to_tuple(), s.velocity.to_tuple(), s.system_velocity.to_tuple(),
           s.coupled_hands, s.field_spent, swing, list(s.planted_slots), str(s.method), s.selected_goal]
    if (phase == 'idle_loss' or swing != last_swing or not report['rows'] or now-report['rows'][-1][0] >= .25 or
            body.actor_has_tag('StandFailed') or body.actor_has_tag('StandComplete') or
            row[-2:] != report['rows'][-1][-2:]):
        report['rows'].append(row)
    last_swing = swing
    assert not body.actor_has_tag('StandFailed'), row
    if case in ('field', 'edge', 'ceiling', 'course', 'roll', 'carrier'):
        assert not s.suppressed
    if case in ('bare', 'bareedge'):
        assert s.suppressed and s.field_force.length() == 0.
        assert report.setdefault('fieldImpulse', s.field_impulse.to_tuple()) == s.field_impulse.to_tuple()
    sample(body, s)
    if phase in ('cut', 'impact', 'contact') and case == 'impact':
        height = body.get_editor_property('Shell').get_world_location().z-report['floor']
        assert height >= 50., (height, row)
        report['minHeight'] = min(report.get('minHeight', height), height)
        report['shellLoad'] = max(report.get('shellLoad', 0.), s.contact_force.z)
        if short_forecast:
            # При 8 Гц одного прогноза на 0,1 с не хватает даже на кадр.
            # Допускаем перенос остатка с последнего кадра взлёта, но не
            # нарастающее отставание до первого удара.
            assert s.elapsed > old[0] and not report['repeats'], row
            balance = s.elapsed-before.elapsed-(now-mark)
            report.setdefault('credits', []).append(balance)
            assert -.005 < balance < .125 and abs(balance-report['credits'][0]) < .005, row
    if old:
        assert s.elapsed+1.e-8 >= old[0], (row, old[0])
    if old and s.elapsed > old[0]+.00001:
        rate = max((a-b).length() for a, b in zip(s.socket_forces, old[1]))/(s.elapsed-old[0])
        report['rate'] = max(report['rate'], rate)
        limit = report.get('limit', 3500.)
        assert rate <= limit+.01, (row, rate, limit)
        if limit != 3500.:
            report['reducedPeak'] = max(report.get('reducedPeak', 0.), rate)
        last_change = now
    elif old and (s.velocity.length() > .01 or s.angular_velocity.length() > .0001 or
                  any(v.length() > .01 for v in s.hand_velocities)):
        report['repeats'] += 1
        key = str(s.selected_goal)+':'+str(s.method)+':'+str(len(s.planted_slots))
        report['stalled'][key] = report['stalled'].get(key, 0)+1
        report['worstDelay'] = max(report['worstDelay'], now-last_change)
        assert now-last_change < 3., ('нет продвижения физики', row)
        if len(report.setdefault('delays', [])) < 12:
            report['delays'].append(row)
    old_elapsed = old[0] if old else None
    if old and s.elapsed > old_elapsed:
        delta = s.linear_impulse-old[2]-(s.velocity-old[3])*5.
        spin = s.angular_impulse-old[4]-(s.angular_velocity-old[5])*50.
        assert delta.length() < .01 and spin.length() < .01, (row, delta, spin)
    old = (s.elapsed, list(s.socket_forces), s.linear_impulse, s.velocity, s.angular_impulse, s.angular_velocity)
    if standup:
        test = report['case']
        assert now < 150. and not report['repeats'], row
        if phase == 'rise' and test == 'openfall' and not s.planted_slots and p.z > 14. and max(
                (v-s.velocity).length() for v in s.hand_velocities) > 70.:
            # В момент отключения кисти ещё летят к гнёздам. Первым
            # пола может коснуться навершие, а не оболочка.
            report['release'] = row
            report['wristSpeeds'] = [v.to_tuple() for v in s.hand_velocities]
            forecasts(w, False)
            assert api.suppress_telekinesis(body, True)
            handover(s, api.gait_motion(body))
            phase, mark, before = 'descent', now, s
        elif phase == 'rise' and s.reached:
            assert not s.planted_slots and abs(s.field_force.z-5684.) < .002
            tilt = {'inverted': 180., 'sideways': 90., 'leanfall': 6.}.get(test, 0.)
            if tilt and 'rotating' not in report:
                goal = u.BeholderMotionGoal()
                goal.center, goal.seconds = origin+up*155., 5.
                goal.orientation = u.Rotator(roll=tilt)
                assert api.request_gait_motion(body, [goal]), row
                report['rotating'] = row
                return False
            assert abs(body.get_actor_up_vector().z-math.cos(math.radians(tilt))) < .001
            if test in ('returnfall', 'fallbackfall', 'unreachable'):
                # Прерываем ещё не исполненное желание. После падения оно
                # достижимо на лапах, но уже требует нового плана с пола.
                forecast = u.BeholderMotionGoal()
                forecast.center = origin+u.Vector(115., 0., 105.-report['startHeight'])
                forecast.seconds = 1.
                choices = [forecast]
                if test != 'returnfall':
                    high = u.BeholderMotionGoal()
                    high.center, high.seconds, high.priority = origin+up*200., 1., 5
                    choices = [high, forecast] if test == 'fallbackfall' else [high]
                assert api.request_gait_motion(body, choices)
                s = api.gait_motion(body)
                assert not s.reached and s.selected_goal == 0 and str(s.method) == 'Levitate'
                report['target'] = (forecast.center-origin).to_tuple()
            report['release'] = row
            report['orientation'] = body.get_actor_rotation().to_tuple()
            if test != 'midfall':
                forecasts(w, False)
            if test in ('limping', 'faultleg'):
                assert api.set_gait_leg_health(body, 0, .05 if test == 'limping' else 0.)
                s = api.gait_motion(body)
                if test == 'faultleg':
                    assert s.socket_forces[0].length() < .001
                    old = (s.elapsed, list(s.socket_forces), s.linear_impulse, s.velocity, s.angular_impulse, s.angular_velocity)
            assert api.suppress_telekinesis(body, True)
            handover(s, api.gait_motion(body))
            phase, mark, before = 'descent', now, s
            u.SystemLibrary.execute_console_command(w, 'log LogTemp verbose')
        elif phase == 'descent':
            assert s.suppressed or 'restored' in report
            assert s.elapsed > old_elapsed and now-mark < 35., row
            if test in ('returnfall', 'fallbackfall', 'unreachable'):
                assert not s.reached, row
                if 'planted' not in report:
                    assert s.selected_goal == 0, row
            height = body.get_editor_property('Shell').get_world_location().z-report['floor']
            assert height >= 50., (row, height)
            if test == 'openfall' and 'hit' in report and report['rows'][-1] is row:
                report.setdefault('settling', []).append([now, s.angular_velocity.to_tuple(),
                    max(v.length() for v in s.hand_velocities), s.contact_force.z,
                    s.hand_velocities[0].to_tuple(), s.socket_forces[0].to_tuple()])
            report['minHeight'] = min(height, report.get('minHeight', height))
            report['shellLoad'] = max(report.get('shellLoad', 0.), s.contact_force.z)
            if test == 'latefield' and height < 114. and 'restored' not in report:
                assert api.suppress_telekinesis(body, False)
                handover(s, api.gait_motion(body))
                report['restored'] = row
            # При вернувшемся поле с конца удара до конца кадра реакция
            # уже может исчезнуть. Изменение импульса девяти тел за вычетом
            # тяжести и интеграла поля даёт импульс пола до захвата лап.
            if test == 'latefield' and 'restored' in report and now > report['restored'][0] and 'hit' not in report:
                impact = (s.system_velocity-before.system_velocity)*5.8+up*(5684.*(s.elapsed-before.elapsed))-(s.field_impulse-before.field_impulse)
                if impact.z > 1.:
                    assert height < 50.3 and not s.planted_slots and abs(impact.x)+abs(impact.y) < .01
                    report['floorImpulse'] = impact.to_tuple()
                    report['hit'] = row
                    forecasts(w, True)
                else:
                    assert s.field_spent > 5684. and s.system_velocity.z > report['restored'][4][2]
            if s.contact_force.z > 0.:
                assert height < 50.3
                if 'hit' not in report:
                    report['hit'] = row
                    if test == 'openfall':
                        report['extension'] = [(m.get_world_location()-body.get_actor_location()).length() for m in mounts]
                        assert max(report['extension']) > 60. and not s.planted_slots
                    forecasts(w, True)
            if test != 'midfall' and 'hit' not in report:
                if test == 'openfall':
                    if (s.system_velocity-before.system_velocity+up*(980.*(s.elapsed-before.elapsed))).length() > .01:
                        report.setdefault('handHit', row)
                elif 'restored' not in report:
                    assert (s.system_velocity-before.system_velocity+up*(980.*(s.elapsed-before.elapsed))).length() < .01
                return False
            if str(s.method) == 'Gather':
                report.setdefault('gather', row)
            if str(s.method) == 'GetUp':
                report.setdefault('push', row)
            if test == 'getupview' and 'push' in report:
                n = len(report['images'])
                if n < 6 and s.elapsed-report['push'][1] >= (0., 1., 2.1, 3.25, 5.1, 6.)[n]:
                    capture(w, row)
            if len(s.planted_slots) == 4:
                report.setdefault('planted', row)
                if height < 51. and s.contact_force.z > 0. and sum(f.z for f in s.support_forces) > 100.:
                    report.setdefault('shared', [s.elapsed, s.contact_force.z, [f.z for f in s.support_forces]])
            if len(s.planted_slots) != 4 or height < 104.99 or not (s.reached or (
                    test == 'openfall' and str(s.method) == 'GetUp' and s.velocity.length() < .001) or (
                    test in ('returnfall', 'fallbackfall') and str(s.method) == 'Walk') or (
                    test == 'unreachable' and str(s.method) == 'GetUp' and abs(s.contact_force.z) < .01
                    and s.velocity.length() < .001)):
                return False
            assert abs(height-105.) < .01 and abs(s.contact_force.z) < .01
            assert s.velocity.length() < .001 and s.angular_velocity.length() < .0001
            assert api.drive_acceleration(body).length() < .01 and api.drive_moment(body).length() < .001
            assert body.get_editor_property('StanceValid') and len(previous) == 4
            if test != 'midfall':
                assert 'push' in report and 'hit' in report and report['planted'][1] > report['hit'][1]
            if test == 'inverted':
                assert set(s.planted_slots) == {1, 3, 5, 7}
            if test in ('limping', 'faultleg'):
                assert 0 not in s.planted_slots
            if 'push' in report:
                assert 'shared' in report
            report['standing'] = row
            report['endOrientation'] = body.get_actor_rotation().to_tuple()
            phase, mark = ('returning' if test in ('returnfall', 'fallbackfall') else 'resting'), now
            if test in ('obstruct', 'jam'):
                point, side = shaft_obstacle(w, 0)
                goal = u.BeholderMotionGoal()
                goal.center, goal.seconds = body.get_actor_location()+side*32., 3.
                report['target'] = (goal.center-origin).to_tuple()
                assert api.request_gait_motion(body, [goal])
                assert str(api.gait_motion(body).method) == 'Stance'
                deck = block(w, point, side)
                phase = 'avoid'
        elif phase == 'avoid':
            assert now-mark < 40. and s.suppressed
            if str(s.method) != 'Stance' and 'detected' not in report:
                report['detected'] = row
                if test == 'obstruct':
                    deck.set_actor_enable_collision(False)
            report.setdefault('pressure', []).append([s.elapsed, s.support_forces[0].length(),
                                                       list(s.planted_slots), str(s.method)])
            if 0 not in s.planted_slots:
                assert 'unloaded' in report and set(s.planted_slots) >= {2, 4, 6}, row
                report.setdefault('removed', row)
                socket = mounts[0].get_owner().get_editor_property('LegRoot').get_world_location()
                if (mounts[0].get_world_location()-socket).length() < .001:
                    report.setdefault('withdrawn', row)
            elif s.support_forces[0].length() < .001:
                report.setdefault('unloaded', row)
            if s.reached:
                assert 'withdrawn' in report and len(s.planted_slots) == 4
                assert report['detected'][1] < report['unloaded'][1] < report['removed'][1] < report['withdrawn'][1]
                if test == 'jam':
                    assert deck.get_actor_enable_collision()
                assert (p-u.Vector(*report['target'])).length() < .1 and s.selected_goal == 0
                phase, mark = 'resting', now
        elif phase == 'returning':
            assert s.suppressed and s.selected_goal == int(test == 'fallbackfall') and now-mark < 90., row
            if s.reached:
                assert (p-u.Vector(*report['target'])).length() < .1 and report['swings'] > 0, row
                report['resumed'] = row
                phase, mark = 'resting', now
        elif phase == 'resting':
            assert s.reached == (test not in ('unreachable', 'openfall')) and len(s.planted_slots) == 4 and s.elapsed > old_elapsed, row
            assert s.velocity.length() < .001 and s.angular_velocity.length() < .0001
            if now-mark > .5:
                if test == 'getupview':
                    assert len(report['images']) == 6 and all((home/f).stat().st_size > 1000 for f in report['images'])
                report['finish'] = row
                return True
        return False
    if bridge:
        if p.x > 53. and 'verbose' not in report:
            u.SystemLibrary.execute_console_command(w, 'log LogTemp verbose')
            report['verbose'] = now
        if p.x > 62. and 'quiet' not in report and report['case'] != 'gapdamp' and not vines:
            u.SystemLibrary.execute_console_command(w, 'log LogTemp display')
            report['quiet'] = now
        assert now < 650. and report['repeats'] < 3, row
        if str(s.method) == 'Brachiation':
            swing_frame(w, s, row)
        if report['case'] == 'vineredirect' and 'redirect' in report and now > report['redirect'][0]:
            assert s.selected_goal == 0 and s.suppressed and not report['repeats']
            assert now-report['redirect'][0] < 16. and len(report['arcs']) == 1
            if str(s.method) == 'Stance':
                report.setdefault('redirected', row)
            if s.reached:
                assert 'redirected' in report and 'caught' in report['arcs'][0]
                assert (p-u.Vector(*report['target'])).length() < .01 and not swing
                assert set(s.planted_slots) == {1, 3, 5, 7} and s.velocity.length() < .001
                assert s.angular_velocity.length() < .0001 and all(v.length() < .001 for v in s.hand_velocities)
                report.setdefault('stopped', row)
                if s.elapsed-report['stopped'][1] > .5:
                    report['held'] = row
                    return True
            return False
        if report['case'] == 'vineweak':
            load = max(s.support_forces[i].length() for i in (1, 3, 5, 7))
            assert not report.get('arcs') and load <= 2890.001
            report['peakRoof'] = max(report.get('peakRoof', 0.), load)
            if len(s.planted_slots) == 3 and all(i%2 for i in s.planted_slots):
                report['singleSteps'] = report.get('singleSteps', 0)+int(swing != report.get('lifting'))
                report['lifting'] = swing
        if report['case'] in ('vineweak', 'vineblock') and p.x > 382.:
            assert 'ceiling' in report and not report.get('arcs') and not report['repeats']
            report['walked'] = row
            return True
        if report['case'] == 'vineloss':
            if 'lost' not in report and len(s.planted_slots) == 2 and str(s.method) == 'Brachiation' and p.z < -10.:
                report['lost'] = row
                deck.set_actor_enable_collision(False)
            elif 'lost' in report:
                assert s.elapsed > old_elapsed and not s.planted_slots and not s.reached
                assert str(s.method) != 'Brachiation' and not report['repeats']
                if s.elapsed-report['lost'][1] >= .45:
                    assert p.z < -65. and s.system_velocity.z < -350.
                    report['fall'] = row
                    return True
        planted = set(s.planted_slots)
        if planted == {0, 2, 5, 7}:
            report.setdefault('mixed', row)
        if planted == {1, 3, 5, 7}:
            report.setdefault('ceiling', row)
            if 'roofPose' not in report:
                report['roofPose'] = [(m.get_world_location()-body.get_actor_location()).to_tuple() for m in mounts]
                report['sockets'] = [(r.get_world_location()-body.get_actor_location()).to_tuple() for r in roots]
        if report['case'] == 'vineprobe' and p.x > 435.:
            assert len(report.get('arcs', [])) >= 2, row
            return True
        if report['case'] == 'gapview':
            n = len(report['images'])
            if n < 6 and p.x >= (55., 59.97, 90., 312., 615., 820.)[n]:
                capture(w, row)
        if gap_fault:
            third = report['case'] == 'gapthree'
            earlier = report['case'] == 'gappair'
            event = (p.x > 61. and len(planted) == 3 and {5, 7} <= planted if third else
                     planted == {0, 2, 5, 7} and p.x >= (56. if earlier else 59.98))
            if 'interrupted' not in report and event:
                assert p.x < (64. if third else 57. if earlier else 60.01) and not s.reached
                report['interrupted'] = row
                u.SystemLibrary.execute_console_command(w, 'beholder.TestNoForecast 2')
            elif 'interrupted' in report and 'physics' not in report:
                assert now-report['interrupted'][0] < .5 and planted == set(report['interrupted'][8]), row
                if str(s.method) == 'Physics':
                    report['physics'] = row
                    forecasts(w, True)
            elif 'physics' in report and 'resumed' not in report:
                assert now-report['physics'][0] < 25., row
                if p.x > 100. and str(s.method) == 'Walk':
                    report['resumed'] = row
        if report['case'] in ('gapstart', 'gapfast') and p.x > 125.:
            assert 'mixed' in report and not report['repeats']
            report['handoff'] = row
            return True
        if case == 'gap':
            assert s.suppressed and not s.field_spent
        if report['case'] == 'gapcut' and 'cut' not in report and 'mixed' in report and p.x >= 59.:
            assert api.suppress_telekinesis(body, True)
            handover(s, api.gait_motion(body))
            report['cut'] = row
        if 'cut' in report and now > report['cut'][0]:
            assert s.suppressed
        if body.actor_has_tag('StandComplete'):
            assert 'mixed' in report and 'ceiling' in report and not report['repeats']
            if vines and report['case'] != 'vinewalk':
                assert len(report.get('arcs', [])) >= 3
                assert all('caught' in a for a in report['arcs'])
                if report['case'] == 'vinecut':
                    assert 'cut' in report
                if report['case'] == 'vinewish':
                    assert 'refusedStep' in report
                if report['case'] == 'vineview':
                    assert len(report['images']) == 8 and all((home/f).stat().st_size > 1000 for f in report['images'])
            distance = (p-u.Vector(1500. if vines else 900., 0., 0.)).length()
            assert planted == {0, 2, 4, 6} and ('arrival' in report or distance < .1), row
            assert report['case'] != 'gapcut' or 'cut' in report
            assert not gap_fault or 'resumed' in report
            if report['case'] == 'gaprest' or vines:
                # Навигатор достиг точки. Это ещё не означает, что остаток
                # тормозной тяги уравновешен после передачи управления.
                arrival = report.setdefault('arrival', row)
                assert now-arrival[0] < 15. and s.elapsed > old_elapsed and not swing, row
                report['postDistance'] = max(report.get('postDistance', 0.), distance)
                quiet = (s.velocity.length() < .001 and s.angular_velocity.length() < .0001 and
                         all(v.length() < .001 for v in s.hand_velocities) and
                         api.drive_acceleration(body).length() < .01 and api.drive_moment(body).length() < .001)
                if not quiet:
                    report.pop('quietSince', None)
                    return False
                if report['case'] == 'vinefield':
                    # ClawContacts выдаёт только нагруженные треноги. Поле
                    # может удерживать стойку с разгруженной последней кистью.
                    feet = list(s.planted_slots)
                    net = s.field_force+s.contact_force+sum(s.support_forces, zero)
                    center = body.get_editor_property('Shell').get_world_location()
                    moment = s.field_torque+s.contact_torque
                    for i in range(8):
                        arm = (roots[i] if i in planted else mounts[i]).get_world_location()-center
                        moment += arm.cross(s.socket_forces[i]+s.seat_forces[i]+s.tether_forces[i])*.01
                    frame = dict(elapsed=s.elapsed, valid=body.get_editor_property('StanceValid'),
                                 loaded=sorted(previous), field=s.field_force.to_tuple(),
                                 net=net.to_tuple(), moment=moment.to_tuple(),
                                 forces=[s.support_forces[i].to_tuple() for i in feet],
                                 heads=[mounts[i].get_world_location().to_tuple() for i in feet],
                                 angles=[mounts[i].get_world_rotation().to_tuple() for i in feet])
                    history = report.setdefault('fieldStand', [])
                    history.append(frame)
                    assert frame['valid'] and feet == [0, 2, 4, 6] and not s.suppressed, frame
                    assert (net-up*5684.).length() < .01 and moment.length() < .01, frame
                    assert 3 <= len(previous) <= 4 and set(previous) <= planted
                    for i in feet:
                        assert len(previous.get(i, ())) == (3 if s.support_forces[i].length() else 0)
                    for key in ('heads', 'angles'):
                        assert all(math.dist(a, b) < .001 for a, b in zip(history[0][key], frame[key]))
                else:
                    assert body.get_editor_property('StanceValid') and len(previous) == 4
                settled = report.setdefault('quietSince', row)
                if min(now-settled[0], s.elapsed-settled[1]) < .5:
                    return False
            if report['case'] == 'gapview':
                assert len(report['images']) == 6 and all((home/f).stat().st_size > 1000 for f in report['images'])
            report['finish'] = row
            return True
        return False
    if phase == 'rest_cut':
        # При отключении в покое все скорости нулевые. Признак потери
        # равновесия — остаток силы и момента, а не движение в прошлом кадре.
        assert s.suppressed and not report['repeats'] and now-mark < 12., row
        assert list(s.planted_slots) == list(before.planted_slots) and not swing
        dt = s.elapsed-before.elapsed
        if 'response' not in report:
            report['response'] = row
            assert 0. < dt <= now-mark+.0001 and s.system_velocity.dot(before.field_force) < -.01, row
        travel = (p-u.Vector(*report['disabled'][2])).length()
        report['travel'] = max(report.get('travel', 0.), travel)
        # Скорость проходит через нуль и в середине раскачки. Проверять
        # равновесие после завершения регулятора и ещё четверть секунды.
        assert abs(dt-(now-mark)) < .005, row
        if not s.reached:
            assert 'settled' not in report, row
            return False
        assert s.velocity.length() <= .001 and s.angular_velocity.length() <= .0001, row
        assert report['travel'] > .001 and api.drive_acceleration(body).length() < .01
        assert api.drive_moment(body).length() < .001
        report['resultant'] = sum(s.support_forces, zero).to_tuple()
        assert (u.Vector(*report['resultant'])-up*5684.).length() < .01
        settled = report.setdefault('settled', row)
        serial = body.get_editor_property('GaitCommandSerial')
        assert body.get_editor_property('GaitActive') and report.setdefault('settledSerial', serial) == serial
        assert max(v.length() for v in s.hand_velocities) < .001
        assert (p-u.Vector(*settled[2])).length() < .001
        report['held'] = row
        return now-mark >= .5 and now-settled[0] >= .25
    if phase == 'idle_loss':
        dt = now-mark
        assert dt < 1. and not s.reached and str(s.method) == 'Physics' and s.suppressed, row
        assert not s.planted_slots and not s.contact_force.length() and not report['repeats']
        report.setdefault('releasedHands', []).append(dict(time=dt, elapsed=s.elapsed-before.elapsed,
            speeds=[v.length() for v in s.hand_velocities], forces=[v.length() for v in s.socket_forces],
            hands=[(m.get_world_location()-body.get_actor_location()).to_tuple() for m in mounts],
            drives=[v.to_tuple() for v in s.socket_forces],
            limits=list(s.leg_limits), tension=list(s.tension_impulses)))
        assert abs(s.elapsed-before.elapsed-dt) < .0001, row
        assert (s.system_velocity-before.system_velocity+up*(980.*dt)).length() < .01, row
        report.setdefault('response', row)
        report['fall'] = row
        if dt < .825:
            return False
        assert report['tension'] > 0.
        forecasts(w, True)
        return True
    if phase == 'order':
        assert now-mark < 120. and not report['repeats'], row
        if case == 'redirect' and 'redirect' not in report:
            assert not s.reached, row
            if not swing or s.velocity.x < .1 or s.hand_velocities[swing[0]].length() < 5.:
                return False
            new = u.BeholderMotionGoal()
            new.center, new.seconds = origin+u.Vector(-16., 20., 0.), 2.
            new.stealth = True
            assert api.request_gait_motion(body, [new]), row
            after = api.gait_motion(body)
            handover(s, after)
            assert after.selected_goal == 0 and not after.reached and after.suppressed
            report['redirect'] = row
            return False
        if not s.reached:
            return False
        end = u.Vector(-16., 20., 0.) if case == 'redirect' else u.Vector(24., 0., 0.)
        assert (p-end).length() < .01 and s.velocity.length() < .001 and s.angular_velocity.length() < .001, row
        report['arrived'] = row
        if rest_cut:
            report['load'] = s.field_force.to_tuple()
            assert s.field_force.length() > 250. and len(s.planted_slots) == 4, report['load']
            rest = now-report.setdefault('atRest', now)
            elapsed = s.elapsed-report.setdefault('atRestElapsed', s.elapsed)
            force_time = s.field_impulse-u.Vector(*report.setdefault('atRestImpulse', s.field_impulse.to_tuple()))
            assert abs(elapsed-rest) < .0001 and (force_time-s.field_force*elapsed).length() < .01
            if rest < .25:
                return False
            assert api.suppress_telekinesis(body, True)
            cut = api.gait_motion(body)
            handover(s, cut)
            assert cut.suppressed and not cut.field_spent
            report['disabled'] = row
            report['unbalanced'] = api.drive_acceleration(body).to_tuple()
            assert (api.drive_acceleration(body)+s.field_force/5.).length() < .01
            phase, mark, before = 'rest_cut', now, s
            return False
        return True
    if forced and str(s.method) == 'Physics':
        assert s.elapsed > old_elapsed and s.suppressed and not report['repeats'], row
        report.setdefault('live', row)
        report['liveFrames'] = report.get('liveFrames', 0)+1
        if case not in ('impact', 'wedge') and now-report['live'][0] >= .125:
            forecasts(w, True)
            report['resume'] = now
    if case == 'corner':
        if 'hunt' not in report:
            if body.actor_has_tag('StandComplete'):
                target.set_actor_location(origin+u.Vector(280., 0., 0.), False, True)
                navigator.call_method('RequestHunt', (body, target, 0., 3))
                assert navigator.get_editor_property('Pursuing') and navigator.get_editor_property('Active')
                report['hunt'] = now
            return False
        # Смена курса в начале переноса, пока есть время проверить второй шаг.
        if 'changed' not in report and swing and s.velocity.length() > .1:
            target.set_actor_location(origin+u.Vector(280., 85., 0.), False, True)
            report['changed'] = row
        if 'changed' in report and p.y > 4.:
            assert s.suppressed and not report['repeats']
            report['turned'] = row
            return True
        assert navigator.get_editor_property('Active') and now-report['hunt'] < 180.
        return False
    if case == 'noticeview':
        assert s.suppressed and not report['repeats']

        def shot(name):
            path = home/(tag+'_'+name+'.png')
            report['images'].append(path.name)
            u.SystemLibrary.execute_console_command(w, 'Shot -nosuffix filename='+path.as_posix())

        if 'conflict' not in report and swing and s.velocity.length() > 1.:
            assert not api.knows_support(body, deck)
            serial = body.get_editor_property('GaitCommandSerial')
            bad = u.BeholderMotionGoal()
            # Прыжок требует всех четырёх исходных захватов.
            bad.center, bad.seconds, bad.jump = body.get_actor_location()+u.Vector(80., 0., 0.), 1., True
            for _ in range(5):
                assert not api.set_gait_facing(body, u.BeholderFacing.TRAVEL, None)
                assert not api.request_gait_motion(body, [bad])
            assert body.get_editor_property('GaitCommandSerial') == serial
            after = api.gait_motion(body)
            assert after.velocity == s.velocity and after.angular_velocity == s.angular_velocity
            assert list(after.hand_velocities) == list(s.hand_velocities)
            assert list(after.socket_forces) == list(s.socket_forces)
            assert list(after.planted_slots) == list(s.planted_slots)
            report['conflict'] = now
            shot('conflict')
        elif 'conflict' in report and 'expired' not in report and now-report['conflict'] > 8.5:
            report['expired'] = now
            shot('expired')
        if 'learned' not in report and api.knows_support(body, deck):
            report['learned'] = now
            shot('material')
        if body.actor_has_tag('StandComplete'):
            assert report['conflict'] < report['expired'] and report['learned'] > report['conflict']
            assert all((home/name).stat().st_size > 1000 for name in report['images'])
    if case == 'rate':
        changes = report.setdefault('changes', [])
        if len(changes) < 2 and p.x > 120.+len(changes)*140. and bool(swing) == (not changes):
            limit = 3000. if not changes else 3500.
            u.SystemLibrary.execute_console_command(w, 'beholder.LegForceRate '+str(limit))
            changes.append([s.elapsed, p.x, swing, limit])
            report['limit'] = limit
        if p.x >= 400.:
            assert len(changes) == 2 and report['reducedPeak'] > 100. and not report['repeats']
            return True
    if case == 'stepcut':
        if 'disabled' not in report and swing and p.x > 25. and s.velocity.length() > 1. and s.field_spent > 1.:
            assert api.suppress_telekinesis(body, True)
            cut = api.gait_motion(body)
            assert cut.suppressed and not cut.field_spent and cut.velocity == s.velocity
            assert cut.angular_velocity == s.angular_velocity and list(cut.planted_slots) == list(s.planted_slots)
            assert list(cut.hand_velocities) == list(s.hand_velocities) and list(cut.socket_forces) == list(s.socket_forces)
            report['disabled'] = row
        elif 'disabled' in report:
            assert s.suppressed and not report['repeats']
            if s.elapsed-report['disabled'][1] >= 1. and len(s.planted_slots) == 4:
                if vary:
                    assert report['maxDt'] > 3.*report['minDt']
                report['after'] = row
                return True
    if case in ('loss', 'trip', 'split', 'drop', 'shove') and body.actor_has_tag('StandDisturbed'):
        report.setdefault('loss', row)
        report['fewest'] = min(report.get('fewest', 8), len(s.planted_slots))
        if s.reached and str(s.method) in ('Swing', 'Damp', 'Brake'):
            report.setdefault('arrested', row)
    if case in ('rimcut', 'hang') and phase == 'run' and len(s.planted_slots) == 2 and s.field_spent > 100.:
        report['sockets'] = [(m.get_world_location()-body.get_actor_location()).to_tuple() for m in mounts]
        if forced:
            forecasts(w, False)
        assert api.suppress_telekinesis(body, True)
        cut = api.gait_motion(body)
        if forced:
            assert str(cut.method) == 'Physics'
            handover(s, cut)
        assert cut.suppressed and not cut.field_spent
        assert cut.velocity == s.velocity and cut.angular_velocity == s.angular_velocity
        assert list(cut.planted_slots) == list(s.planted_slots)
        assert list(cut.hand_velocities) == list(s.hand_velocities)
        assert list(cut.socket_forces) == list(s.socket_forces)
        if request_on_pair:
            # В штатной фазе две опоры допустимы. Конфликт создаёт новая
            # команда: обычный шаг с двух захватов пока не рассчитан.
            step = u.BeholderMotionGoal()
            step.center, step.seconds = body.get_actor_location()+u.Vector(30., 0., 0.), 1.
            assert not api.request_gait_motion(body, [step])
            held = api.gait_motion(body)
            assert list(held.planted_slots) == list(cut.planted_slots)
            assert held.velocity == cut.velocity and held.angular_velocity == cut.angular_velocity
            assert list(held.socket_forces) == list(cut.socket_forces)
            report['refusedStep'] = row
        phase, mark, before = 'rimcut', now, s
    elif phase == 'rimcut':
        if case == 'hang' and (not report.get('rotation') or now-report['rotation'][-1][0] >= .09):
            report.setdefault('rotation', []).append([now, body.get_actor_rotation().to_tuple(),
                s.angular_velocity.to_tuple(), s.socket_forces[4].to_tuple(), list(s.planted_slots)])
        assert s.suppressed and (s.reached or s.elapsed > old_elapsed), row
        assert str(s.method) in ('Swing', 'Inertia', 'Brake') or forced and str(s.method) == 'Physics', row
        assert set(before.planted_slots).issubset(s.planted_slots)
        if now-mark >= .15-1.e-6 and 'rim' not in report:
            report['rim'] = [s.elapsed-before.elapsed, (s.velocity-before.velocity).to_tuple(),
                             (s.angular_velocity-before.angular_velocity).to_tuple(), str(s.method)]
            assert (s.velocity-before.velocity).length() > 1.
            if case == 'rimcut':
                return True
        if case == 'hang':
            if request_on_pair:
                report['settleSeconds'] = now-mark
                assert now-mark < 40., row
            else:
                assert now-mark < 15., row
            if s.reached:
                if forced:
                    assert report['liveFrames'] >= 2 and 'resume' in report
                assert s.velocity.length() < .01 and s.angular_velocity.length() < .0001
                assert len(s.planted_slots) >= 2
                report['settled'] = row
                return True
            return False
    if phase == 'rimcut':
        assert now-mark < 1.
    if case == 'view' and swing and s.hand_velocities[swing[0]].length() > 8.:
        n = len(report['images'])
        if n < 3 and report['swings'] >= 1+2*n:
            path = home/(tag+'_'+str(n)+'.png')
            report['images'].append(path.name)
            u.SystemLibrary.execute_console_command(w, 'Shot -nosuffix filename='+path.as_posix())
    if case == 'view' and p.x > 85. and len(report['images']) == 3:
        return all((home/name).is_file() and (home/name).stat().st_size > 1000 for name in report['images'])
    if case == 'wedge':
        center = body.get_editor_property('Shell').get_world_location()
        if phase == 'rise':
            if not s.reached:
                return False
            assert not s.planted_slots and abs(p.z-155.) < .002
            planes = trough(w, center)
            forecasts(w, False)
            assert api.suppress_telekinesis(body, True)
            handover(s, api.gait_motion(body))
            phase, mark, before = 'trough', now, s
            return False
        assert str(s.method) == 'Physics' and now-mark < 2. and not s.planted_slots, row
        assert abs(s.elapsed-before.elapsed-(now-mark)) < .02, row
        if phase == 'release':
            dt = s.elapsed-before.elapsed
            assert dt > 0. and not s.contact_force.length(), row
            assert (s.system_velocity-before.system_velocity+up*(980.*dt)).length() < .01, row
            if dt >= .25:
                assert p.z < report['settled'][2][2]-30., row
                report['released'] = row
                forecasts(w, True)
                return True
            return False
        gaps = [(center-point).dot(n)-50. for _, n, point in planes]
        assert min(gaps) >= 0., (gaps, row)
        learned = [api.knows_support(body, cube) for cube, _, _ in planes]
        if any(learned):
            assert all(learned) and max(gaps) < .065 and s.velocity.length() < .01, (learned, gaps, row)
            report.setdefault('impact', row)
            if now-report['impact'][0] >= .5:
                assert (s.contact_force-up*5684.).length() < .01 and s.angular_velocity.length() < .0001
                report.update(load=s.contact_force.to_tuple(), gaps=gaps, settled=row)
                if remove_planes:
                    for cube, _, _ in planes:
                        cube.set_actor_enable_collision(False)
                    phase, mark, before = 'release', now, s
                    return False
                forecasts(w, True)
                return True
        else:
            assert abs(s.system_velocity.z+980.*(s.elapsed-before.elapsed)) < .01, row
        return False
    if case in ('cut', 'impact') and phase == 'rise' and not s.planted_slots and max(
            (v-s.velocity).length() for v in s.hand_velocities) > 70. and p.z > 14.:
        before = s
        if forced:
            forecasts(w, False)
        assert api.suppress_telekinesis(body, True)
        cut = api.gait_motion(body)
        if forced:
            assert str(cut.method) == 'Physics', str(cut.method)
            handover(s, cut)
        assert not cut.field_spent and cut.velocity == s.velocity and cut.angular_velocity == s.angular_velocity
        assert list(cut.hand_velocities) == list(s.hand_velocities) and list(cut.socket_forces) == list(s.socket_forces)
        bad = u.BeholderMotionGoal()
        bad.center, bad.seconds = origin+up*5000., .01
        assert not api.request_gait_motion(body, [bad])
        phase, mark = 'cut', now
    elif phase == 'cut':
        dt = s.elapsed-before.elapsed
        assert dt > 0. and not s.field_spent and not s.planted_slots, row
        dv = s.system_velocity-before.system_velocity
        assert (dv+up*(980.*dt)).length() < .01, (row, dv, dt)
        if now-mark >= .09:
            report['coast'] = [dt, dv.to_tuple(), str(s.method)]
            if case == 'cut':
                return True
            phase = 'impact'
    elif phase == 'impact':
        assert s.suppressed and s.elapsed > old_elapsed and now-mark < 1.5, row
        dt = s.elapsed-before.elapsed
        contact = s.system_velocity.z-before.system_velocity.z+980.*dt
        if contact > .1:
            report['contact'] = [dt, contact, p.z, list(s.planted_slots)]
            assert forced or not s.planted_slots
            if short_forecast:
                assert len(report['credits']) >= 2 and 'Inertia' in [r[9] for r in report['rows']]
            if forced:
                assert report['liveFrames'] >= 2 and abs(dt-(now-mark)) < .02
                if after_impact:
                    phase = 'contact'
                    return False
                forecasts(w, True)
            return True
    elif phase == 'contact':
        assert str(s.method) == 'Physics' and not report['repeats'], row
        assert abs(s.elapsed-before.elapsed-(now-mark)) < .02, row
        if s.elapsed-before.elapsed-report['contact'][0] >= .6:
            assert report['shellLoad'] > 0. or s.planted_slots, row
            report['after'] = row
            forecasts(w, True)
            return True
    elif phase == 'rise' and s.reached:
        assert case == 'fly'
        assert abs(p.z-155.) < .002 and abs(s.field_force.z-5684.) < .002
        if live_field:
            forecasts(w, False)
        assert api.suppress_telekinesis(body, True)
        cut = api.gait_motion(body)
        if live_field:
            assert str(cut.method) == 'Physics'
            handover(s, cut)
            report['descent'] = row
        assert not cut.field_spent and cut.velocity == s.velocity and cut.angular_velocity == s.angular_velocity
        assert list(cut.hand_velocities) == list(s.hand_velocities) and list(cut.socket_forces) == list(s.socket_forces)
        phase, mark = 'fall', s.elapsed
    elif phase == 'fall' and s.elapsed-mark > .08:
        assert abs(s.velocity.z+980.*(s.elapsed-mark)) < .01 and not s.field_spent
        before = s.velocity.z
        assert api.suppress_telekinesis(body, False)
        if live_field:
            restored = api.gait_motion(body)
            handover(s, restored)
            assert not restored.suppressed and str(restored.method) == 'Physics'
            report['brake'] = row
        phase, mark = 'recover', s.elapsed
    elif phase == 'recover':
        if live_field:
            assert str(s.method) == 'Physics' and not s.suppressed and not s.planted_slots
            assert not report['repeats'] and s.elapsed > old_elapsed and not s.contact_force.length(), row
            assert abs(s.elapsed-report['descent'][1]-(now-report['descent'][0])) < .002, row
            dt = s.elapsed-mark
            assert abs(s.system_velocity.z-min(0., before+dt*196.)) < .01, row
            assert abs(s.system_velocity.z-s.velocity.z) < .01
            if dt < -before/196.-.005:
                assert abs(s.field_force.z-6820.8) < .01
            elif dt >= -before/196.+.25:
                assert abs(s.field_force.z-5684.) < .01 and s.velocity.length() < .01
                report['held'] = row
                forecasts(w, True)
                return True
            return False
        if s.reached:
            assert abs(s.velocity.z) < .01 and abs(before+(s.elapsed-mark)*196.) < .02
            assert report['thrust'] > 6820.7
            return True
        report['thrust'] = s.field_force.z
    if phase != 'run':
        return False
    if forced and case == 'drop' and 'armed' not in report:
        forecasts(w, False)
        report['armed'] = row
    if case == 'carrier' and p.x > 1.:
        start = report.setdefault('moveAt', now)
        offset = 3.*(1.-math.cos(2.*math.pi*min(1., (now-start)/3.)))
        report['deckTravel'] = max(report.get('deckTravel', 0.), offset)
        report['carried'] = max(report.get('carried', 0.), max(
            (abs(s.hand_velocities[i].y) for i in s.planted_slots), default=0.))
        deck.set_actor_location(deck_start+u.Vector(0., offset, 0.), False, True)
    if case == 'roll':
        report['spin'] = max(report.get('spin', 0.), s.angular_velocity.length())
        report['press'] = max(report.get('press', 0.), s.contact_force.z)
    if case == 'road' and p.x >= 2839.9:
        assert report['swings'] >= 20 and report['recoil'] > 10.
        report['finish'] = row
        return True
    if case == 'surface':
        assert now < 120. and s.suppressed and not report['repeats'], row
        assert len(s.planted_slots) >= 3
        if s.selected_goal == 1:
            if 'mid' not in report:
                assert (p-u.Vector(24., 0., 0.)).length() < .1 and s.velocity.length() < .001, row
                assert report['swings'] and len(s.planted_slots) == 4
                report['mid'] = row
                report['firstSwings'] = report['swings']
            assert not swing and len(s.planted_slots) == 4, row
        if body.actor_has_tag('StandComplete'):
            assert s.reached and str(s.method) == 'Stance' and report['firstSwings'] == report['swings']
            assert (p-u.Vector(48., 0., 0.)).length() < .1 and s.velocity.length() < .001, row
            assert s.angular_velocity.length() < .0001
            end = report.setdefault('finish', row)
            if not idle_loss:
                return True
            # Оба желания завершены. Стойка продолжает нагружать площадку
            # при выключенном навигаторе, пока та действительно существует.
            assert not body.get_editor_property('GaitActive') and len(s.planted_slots) == 4
            assert abs(s.elapsed-end[1]-(now-end[0])) < .0001, row
            report['resultant'] = sum(s.support_forces, zero).to_tuple()
            assert (u.Vector(*report['resultant'])-up*5684.).length() < .01, report['resultant']
            assert api.drive_acceleration(body).length() < .01 and api.drive_moment(body).length() < .001
            if now-end[0] < .5:
                return False
            deck, = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.StaticMeshActor)
                     if abs((a.get_actor_location()-origin).z+115.) < .01 and
                     abs((a.get_actor_location()-origin).y) < .01 and a.get_actor_scale3d().x > 20.
                     and (a.get_actor_location()-origin).x < 2000.]
            assert deck.get_world() == w and 'UEDPIE_' in deck.get_path_name() and api.knows_support(body, deck)
            forecasts(w, False)
            deck.set_actor_enable_collision(False)
            report['beforeRelease'] = dict(hands=[(m.get_world_location()-body.get_actor_location()).to_tuple()
                                                  for m in mounts], drives=[v.to_tuple() for v in s.socket_forces])
            report['removed'] = row
            phase, mark, before = 'idle_loss', now, s
            return False
    if trail_catch:
        # При обычном провале плитки успевает сработать CatchBank. Запрещаем
        # прогнозы только перед самым срывом: отказ на подходе к плитке
        # не должен перехватить проверку. Короткий кадр нужен для наблюдения
        # освобождённой кисти до касания нижней плоскости.
        assert now < 900. and not report['repeats'], row
        if 'armed' not in report:
            if s.selected_goal != 7:
                return False
            assert abs(p.x-4180.) < .1 and not body.actor_has_tag('StandDisturbed')
            u.GameplayStatics.set_global_time_dilation(w, .4)
            report['armed'] = row
        if s.selected_goal == 8:
            assert 'returned' in report and 'lowerTips' in report
            assert abs(p.x-4600.) < .1 and len(s.planted_slots) == 4
            assert s.velocity.length() < .001 and s.angular_velocity.length() < .0001
            report['finish'] = row
            return True
        assert s.selected_goal == 7 and not s.reached, row
        if not body.actor_has_tag('StandDisturbed'):
            # Перейти на мелкий шаг заранее. Иначе остаток времени подхода
            # вместе с первым кадром падения может вместить и новый захват.
            if p.x >= 4469. and swing and 'slow' not in report:
                u.GameplayStatics.set_global_time_dilation(w, .05)
                report['slow'] = row
            if p.x <= 4480.5 or len(s.planted_slots) != 4:
                return False
            assert 'beforeLoss' not in report and str(s.method) == 'Walk', row
            forecasts(w, False)
            report['beforeLoss'] = row
            report['approachCredit'] = now-report['armed'][0]-(s.elapsed-report['armed'][1])
            report['upperTips'] = [(tip-origin).to_tuple() for tip in previous[0]]
            return False
        assert 'beforeLoss' in report and now-report['beforeLoss'][0] < 100., row
        serial = body.get_editor_property('GaitCommandSerial')
        if 'caught' not in report:
            assert str(s.method) == 'Physics' and s.elapsed > old_elapsed
            assert report.setdefault('physicsSerial', serial) == serial
            if list(s.planted_slots) == [2, 4, 6]:
                assert not s.support_forces[0].length() and 0 not in previous
                report.setdefault('lost', row)
                return False
            assert 'lost' in report and list(s.planted_slots) == [0, 2, 4, 6], row
            report['caught'] = row
            forecasts(w, True)
        elif 'returned' not in report:
            assert str(s.method) == 'Walk' and serial == report['physicsSerial'], row
            assert s.elapsed > old_elapsed and list(s.planted_slots) == [0, 2, 4, 6]
            report['returned'] = row
            u.GameplayStatics.set_global_time_dilation(w, 1.)
        # ClawContacts отдаёт только нагруженные когти. В самом подшаге
        # касания захват уже существует, но опорная реакция ещё может быть нулевой.
        if 'lowerTips' not in report:
            assert 0 in s.planted_slots
            if 0 in previous:
                report['lowerTips'] = [(tip-origin).to_tuple() for tip in previous[0]]
                upper, lower = report['upperTips'], report['lowerTips']
                assert len(upper) == len(lower) == 3 and all(abs(a[2]-b[2]-10.) < .01 for a, b in zip(upper, lower))
        return False
    if full_course:
        report.setdefault('goals', {}).setdefault(str(s.selected_goal), [now, p.to_tuple()])
        if p.x >= 20600. and s.selected_goal >= 26:
            assert body.actor_has_tag('StandDisturbed') and report['swings'] > 100
            assert all(str(i) in report['goals'] for i in range(26))
            assert abs(s.velocity.x-20.) < .05
            report['finish'] = row
            return True
    if body.actor_has_tag('StandComplete'):
        assert not full_course and case not in ('rimcut', 'hang', 'road', 'view', 'rate', 'stepcut')
        if case in ('loss', 'trip', 'split', 'drop', 'shove'):
            assert 'loss' in report and len(s.planted_slots) == 4
            if forced:
                assert 'live' in report and 'resume' in report and not report['repeats']
                assert p.x >= 239.9 and abs(p.z+32.) < .01 and s.velocity.length() < .001
        if case in ('walk', 'steps', 'field'):
            assert report['swings'] and report['recoil'] > 1.
        if case == 'carrier':
            assert report['deckTravel'] > 5.9 and report['carried'] > 5.
        if case == 'roll':
            assert report['spin'] > .1 and report['press'] > 0. and p.x > 2000.
            assert s.angular_velocity.length() < .001 and s.velocity.length() < .01
        return True
    return False


def tick(dt):
    global phase, last
    try:
        world = editor.get_game_world()
        if phase == 'end':
            if world or level.is_in_play_in_editor():
                return
            u.unregister_slate_post_tick_callback(handle)
            report.update(passed='error' not in report, finalPIE=False)
            (home/(tag+'.json')).write_text(json.dumps(report, default=str))
            u.EditorPythonScripting.set_keep_python_script_alive(False)
            return
        assert time.monotonic() < deadline, phase
        if phase == 'boot':
            u.SystemLibrary.execute_console_command(editor.get_editor_world(), 'Log LogTemp Verbose')
            phase = 'arena'
            level.editor_request_begin_play()
            return
        if not world or not u.GameplayStatics.get_game_state(world):
            assert phase == 'arena'
            return
        now = u.GameplayStatics.get_time_seconds(world)
        if now == last or now < .35:
            return
        if (vary or report['case'] in ('gapvary', 'gaprest')) and phase == 'run':
            # Только мир изолированного PIE. Меняем именно игровой шаг,
            # в том числе на коротком тормозном участке перед выключением.
            i = report['frames']
            scale = 2.7 if i % 113 == 0 else .92+.31*math.sin(i*2.37)+.19*math.sin(i*.17)
            if 39.6 < (body.get_actor_location()-origin).x < 40.3:
                scale = .32
            u.GameplayStatics.set_global_time_dilation(world, scale)
            report['minDt'] = min(report.get('minDt', 1.), now-last)
            report['maxDt'] = max(report.get('maxDt', 0.), now-last)
        last = now
        assert now < (12000. if full_course else 4500. if case in ('walk', 'field', 'road') else 110. if case == 'rimcut' else 1200.), phase
        if not observe(world, now):
            return
    except Exception:
        report.update(error=traceback.format_exc(), failedPhase=phase)
    phase = 'end'
    if level.is_in_play_in_editor():
        level.editor_request_end_play()


u.EditorPythonScripting.set_keep_python_script_alive(True)
handle = u.register_slate_post_tick_callback(tick)
