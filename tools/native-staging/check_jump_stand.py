"""Наблюдение J в PIE на Lvl_ThirdPerson. Драйвер задаёт case и управляет запуском."""
import json
import time
import traceback

import unreal as u


api = u.BeholderGaitMathLibrary
game = u.GameplayStatics
editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
phase = 'arena'
world = body = None
last = -1.
report = dict(case=case, keys=[], takes=[], images=[], slip=0., rate=0., frames=0, repeats=0)
assert case in ('auto', 'normal', 'slow', 'view', 'controls', 'field', 'main')


def press(w, *names):
    entries = []
    for name in names:
        key = u.Key()
        key.import_text(name)
        entry = u.InputToolsetEntry()
        entry.key, entry.value = key, u.Vector(1, 0, 0)
        entries.append(entry)
    request = u.InputToolsetApplyInputRequest()
    request.world, request.entries = w, entries
    player, = [p for p in u.ObjectIterator(u.InputToolset) if not p.get_name().startswith('Default__')]
    assert player.apply_input(request)
    report['keys'].append([last, '+'.join(names)])


def shot(w, name):
    if case != 'view' or name in report['images']:
        return
    path = home/(tag+'_'+name+'.png')
    u.SystemLibrary.execute_console_command(w, 'Shot -nosuffix filename='+path.as_posix())
    report['images'].append(name)


def sample(w, s, rate):
    global previous, old
    ids, tips, normals, forces = api.claw_contacts(body)
    held = list(s.planted_slots)
    enabled = case == 'field' and 'brake' in report and 'cut' not in report
    assert s.suppressed != enabled and s.coupled_hands
    assert 0. <= s.field_spent <= (6820.80001 if enabled else 0.)
    if not enabled:
        assert not s.field_force.length() and not s.field_torque.length()
    assert (s.linear_impulse-s.velocity*5.).length() < .005
    assert (s.angular_impulse-s.angular_velocity*50.).length() < .005
    current = {}
    for i, tip in zip(ids, tips):
        group = current.setdefault(i, [])
        if i in previous:
            report['slip'] = max(report['slip'], (tip-previous[i][len(group)]).length())
        group.append(tip)
    assert report['slip'] < .01 and all(len(part) == 3 for part in current.values())
    previous = current
    f = list(s.socket_forces)
    for i in range(8):
        assert f[i].length() <= s.leg_limits[i]+.001
        reaction = sum((v*5684. for k, v in zip(ids, forces) if k == i), u.Vector())
        assert (reaction-s.support_forces[i]).length() < .001
        if i not in held:
            assert not reaction.length()
    if old:
        dt = s.elapsed-old[0]
        assert dt >= 0.
        if dt > 1.e-7:
            slew = max((a-b).length() for a, b in zip(old[1], f))/dt
            report['rate'] = max(report['rate'], slew)
            assert slew < 3500.01, (slew, s.elapsed)
        elif s.velocity.length() > .001 or any(v.length() > .001 for v in s.hand_velocities):
            report['repeats'] += 1
            take['maxWait'] = max(take['maxWait'], last-old[2])
            assert last-old[2] < .02 and f == old[1], (n, last, old[2])
    if not old or s.elapsed > old[0]:
        old = (s.elapsed, f, last)
    p = body.get_actor_location()-origin
    row = [last, s.elapsed, p.to_tuple(), s.velocity.to_tuple(), s.system_velocity.to_tuple(),
           body.get_actor_rotation().yaw, s.angular_velocity.z, list(api.swing_slots(body)), held,
           str(s.method), body.get_editor_property('GaitCommandSerial'), rate, s.reached,
           sum(s.support_forces[i].z for i in held if i%2), len(ids)]
    take['rows'].append(row)
    report['frames'] += 1
    if n == 1:
        if s.velocity.length() > .01 and abs(s.angular_velocity.z) > .0001 and row[7]:
            take.setdefault('turn', row)
        if row[5] > 7.:
            shot(w, 'turn')
        return
    assert row[9] == 'Jump', row
    if not held:
        assert not s.contact_force.length() and not ids and 'catch' not in take
        a = take.setdefault('air', row)
        if case == 'field' and n == 2 and enabled:
            b = report['brake']
            expected = min(0., b[4][2]+196.*(s.elapsed-b[1]))
            assert abs(s.system_velocity.z-expected) < .002 and s.field_force.z >= 5684.-.001
            if s.elapsed > b[1]:
                assert s.system_velocity.z > b[4][2]
                report.setdefault('braking', [row, s.field_force.z])
        else:
            assert (s.system_velocity-u.Vector(*a[4])+u.Vector(0, 0, 980.*(s.elapsed-a[1]))).length() < .002
        if case == 'field':
            if n == 2 and not enabled and s.system_velocity.z < 0.:
                press(w, 'K')
                report['brake'] = row
            elif n == 3 and enabled:
                press(w, 'K')
                report['cut'] = row
        if n != 6 or row[10] != a[10]:
            shot(w, 'air'+str(n))
    elif 'air' not in take:
        take['launch'] = row
        take['release'] = max(v.length() for v in s.support_forces)
        if p.z < -20. and n == 2:
            shot(w, 'crouch')
    elif 'catch' not in take:
        assert take['release'] < .001 and take['launch'][3][2] > 0.
        if case == 'field' and n == 2:
            assert 'braking' in report and s.system_velocity.z <= .001
        else:
            assert s.velocity.z < 0.
        assert all(s.hand_velocities[i].length() < .001 and s.support_forces[i].length() < .001
                   for i in held)
        take['catch'] = row
    if s.reached:
        assert 'catch' in take and s.velocity.length() < .001 and s.angular_velocity.length() < .0001
        assert all(v.length() < .001 for v in s.hand_velocities)
        if 'rest' not in take:
            take['rest'] = row
            take['tips'] = [[i, (t-origin).to_tuple(), v.to_tuple()] for i, t, v in zip(ids, tips, normals)]
        if n in (3, 4, 5, 6):
            shot(w, 'rest'+str(n))


def controls(w, tagged, pc, rate):
    global phase, body, camera
    # Эти переключения разрешены только в изолированном мире.
    assert case == 'controls' and (home/'StrideParity.uproject').is_file()
    base = report['base']
    if phase == 'arena':
        game.set_global_time_dilation(w, .75)
        press(w, 'LeftShift', 'J')
        phase = 'left'
        return
    assert last-report['keys'][-1][0] < 40., phase
    if phase in ('left', 'right'):
        assert not tagged and rate == .75 and pc.get_view_target() == view
        if last-report['keys'][-1][0] < .2:
            return
        if phase == 'left':
            press(w, 'RightShift', 'J')
            phase = 'right'
        else:
            u.SystemLibrary.execute_console_command(w, 'beholder.Stand 23')
            phase = 'console'
        return
    if not tagged:
        if phase == 'back':
            assert not u.SystemLibrary.is_valid(body) and pc.get_view_target() == view and rate == .75
            game.set_global_time_dilation(w, base)
            report['returned'] = last
            phase = 'done'
        else:
            assert phase == 'console'
        return
    host, = [a for a in tagged if a.get_class().get_name() == 'BP_BeholderEight_C']
    assert not host.actor_has_tag('StandFailed') and len(tagged) == 2
    if phase in ('console', 'restart', 'other', 'again'):
        if body == host:
            return
        assert not body or not u.SystemLibrary.is_valid(body)
        assert rate == .75 and pc.get_view_target() != view
        body, camera = host, pc.get_view_target()
        if phase == 'other':
            assert body.get_actor_location().z == 2600.
            press(w, 'J')
            phase = 'again'
            return
        assert body.get_actor_location().z == 2570.
        if phase == 'console':
            press(w, 'C')
            phase = 'free'
        else:
            press(w, 'O')
            phase = 'switch' if phase == 'restart' else 'exit'
        return
    assert body == host
    if phase == 'free':
        if pc.get_view_target() == camera or last-report['keys'][-1][0] < .2:
            return
        press(w, 'C')
        phase = 'focus'
    elif phase == 'focus':
        if pc.get_view_target() == camera:
            press(w, 'O')
            phase = 'repeat'
    elif phase != 'back' and rate == .1875:
        assert pc.get_view_target() == camera
        report.setdefault('slow', []).append([last, rate, phase])
        key, phase = {'repeat': ('J', 'restart'), 'switch': ('Y', 'other'), 'exit': ('BackSpace', 'back')}[phase]
        press(w, key)


def observe(w, now):
    global phase, view, camera, body, dummy, origin, previous, old, take, n
    tagged = game.get_all_actors_with_tag(w, 'BeholderStand')
    pc = game.get_player_controller(w, 0)
    rate = game.get_global_time_dilation(w)
    if phase == 'arena':
        assert not tagged and now < 60.
        arena, = [a for a in game.get_all_actors_of_class(w, u.Actor) if a.get_actor_label() == 'Beholder_Gait_Demo']
        if not arena.get_editor_property('StanceValid') or arena.get_editor_property('GaitActive'):
            return
        target, = game.get_all_actors_with_tag(w, 'BeholderCombatDummy')
        dummy = target.get_component_by_class(u.BeholderCombatDummy)
        assert dummy.hits == 0 and api.gait_motion(arena).suppressed
        view = pc.get_view_target()
        report['base'] = rate
        if case == 'controls':
            return controls(w, tagged, pc, rate)
        press(w, 'J')
        phase = 'load'
        return
    assert dummy.hits == 0
    if case == 'controls':
        return controls(w, tagged, pc, rate)
    if phase == 'return':
        if not tagged:
            assert not u.SystemLibrary.is_valid(body) and pc.get_view_target() == view and rate == report['base']
            report['returned'] = now
            phase = 'done'
        return
    if not tagged and phase == 'load':
        assert now-report['keys'][0][0] < 5.
        return
    host, = [a for a in tagged if a.get_class().get_name() == 'BP_BeholderEight_C']
    nav, = [a for a in tagged if a.get_class().get_name() == 'BP_BeholderNavigator_C']
    assert len(tagged) == 2 and host.get_world() == w and 'UEDPIE_' in host.get_path_name()
    if body != host:
        assert not body or not u.SystemLibrary.is_valid(body)
        body, previous, old = host, {}, None
        if phase == 'load':
            camera = pc.get_view_target()
            assert camera != view and isinstance(camera, u.CameraActor)
        n = len(report['takes'])+1
        origin = body.get_actor_location()
        take = dict(start=now, origin=origin.to_tuple(), rows=[], maxWait=0.)
        report['takes'].append(take)
        assert n <= 6 and rate == report['base']
        if n == 1 and case in ('normal', 'slow'):
            press(w, 'O')
        phase = 'deploy'
    assert not body.actor_has_tag('StandFailed'), (n, now, body.get_editor_property('GaitResult'))
    assert pc.get_view_target() == camera
    if n == 1 and case == 'normal' and len(report['keys']) == 2 and now-take['start'] > .4:
        press(w, 'O')
    s = api.gait_motion(body)
    if phase == 'deploy':
        if not (nav.get_editor_property('Active') if n == 1 else str(s.method) == 'Jump'):
            assert now-take['start'] < 50.
            return
        phase = 'run'
    sample(w, s, rate)
    if body.actor_has_tag('StandComplete'):
        assert n == 6 and s.reached and rate == report['base']
        if case == 'field':
            assert 'cut' in report and s.suppressed
        report.setdefault('complete', now)
        if now-report['complete'] >= .5:
            press(w, 'BackSpace')
            phase = 'return'


def tick(dt):
    global phase, world, last
    if 'error' in report or phase == 'done':
        return
    try:
        w = editor.get_game_world()
        if not w or not game.get_game_state(w):
            return
        if world is None:
            assert 'UEDPIE_' in w.get_path_name() and 'Lvl_ThirdPerson' in w.get_path_name()
            world = w
            report['world'] = w.get_path_name()
        assert w == world
        now = game.get_time_seconds(w)
        if now == last or now < .35:
            return
        last = now
        assert now < 350., phase
        observe(w, now)
    except Exception:
        report.update(error=traceback.format_exc(), failedPhase=phase)
