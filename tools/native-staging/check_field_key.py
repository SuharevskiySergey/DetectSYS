"""Проверка K в отдельной PIE UE 5.9. Драйвер задаёт case и tag."""
import json
import time
import traceback
from pathlib import Path

import unreal as u


home = Path(u.Paths.convert_relative_path_to_full(u.Paths.project_dir())).resolve()
assert (home/'StrideParity.uproject').is_file() and Path(__file__).resolve().parent == home
assert case in ('stand', 'flight')
level = u.get_editor_subsystem(u.LevelEditorSubsystem)
editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
assert not level.is_in_play_in_editor() and not editor.get_game_world()
api = u.BeholderGaitMathLibrary
deadline = time.monotonic()+285
report = dict(case=case, rows=[], keys=[], images=[])
phase = 'boot'
last = -1.


def press(w, key_name='K', duration=0.):
    entry = u.InputToolsetEntry()
    key = u.Key()
    key.import_text(key_name)
    entry.key, entry.value = key, u.Vector(1, 0, 0)
    request = u.InputToolsetApplyInputRequest()
    request.world, request.entries, request.duration_seconds = w, [entry], duration
    player, = [p for p in u.ObjectIterator(u.InputToolset) if not p.get_name().startswith('Default__')]
    assert player.apply_input(request)
    report['keys'].append([last, key_name, duration, phase])


def shot(w, name):
    path = home/(tag+'_'+name+'.png')
    report['images'].append(path.name)
    u.SystemLibrary.execute_console_command(w, 'Shot -nosuffix filename='+path.as_posix())


def sample(a):
    assert 'UEDPIE_' in a.get_path_name() and not a.actor_has_tag('StandFailed')
    p = a.get_actor_location()
    s = api.gait_motion(a)
    ids = list(api.claw_contacts(a)[0])
    legs = sum(f.z for f in s.socket_forces)
    report['rows'].append([last, phase, s.suppressed, s.field_spent, legs, p.to_tuple(),
                           s.velocity.to_tuple(), ids, str(s.method), s.elapsed, s.field_force.z])
    assert 0. <= s.field_spent <= (0. if s.suppressed else 5880.00001)
    if s.suppressed:
        assert s.field_force.length() == s.field_torque.length() == 0.
    assert (s.linear_impulse-s.velocity*5.).length() < .005
    assert (s.angular_impulse-s.angular_velocity*50.).length() < .005
    return s, p, ids, legs


def stand(w, now):
    global phase, changed, runner, origin
    if phase in ('ready', 'initial', 'held', 'back'):
        if phase == 'back' and u.GameplayStatics.get_all_actors_with_tag(w, 'BeholderStand'):
            return False
        s, p, ids, legs = sample(body)
        assert (p-start).length() < .001 and len(ids) == 12 and set(ids) == {0, 2, 4, 6}
        assert abs(legs+s.field_force.z-4900.) < .01
        if phase == 'ready':
            # Разрешение поля не разгружает уже устойчивые лапы.
            assert not s.suppressed and abs(legs-4900.) < .01
            report.update(assisted=legs, field=s.field_force.z)
            shot(w, 'on')
            phase, changed = 'initial', now
        elif phase == 'initial':
            assert not s.suppressed
            if now-changed >= .3:
                press(w, duration=.45)
                phase, changed = 'held', now
        elif phase == 'held':
            assert s.suppressed and abs(legs-4900.) < .01
            if 'unassisted' not in report:
                report.update(unassisted=legs)
                shot(w, 'off')
            if now-changed >= .75:
                press(w, 'One')
                phase = 'find'
        else:
            assert not s.suppressed and abs(legs-report['assisted']) < .01
            assert all((home/name).stat().st_size > 1000 for name in report['images'])
            report.update(returned=True)
            return True
        return False
    if phase == 'find':
        tagged = u.GameplayStatics.get_all_actors_with_tag(w, 'BeholderStand')
        if len(tagged) != 2:
            return False
        runner, = [a for a in tagged if a.get_class() == body.get_class()]
        assert runner != body
        origin = runner.get_actor_location()
        rate = u.SystemLibrary.get_console_variable_float_value('beholder.LegForceRate')
        assert rate > 0.
        report['deploymentEnd'] = .75 + 1225. / rate
        phase = 'start'
    assert api.gait_motion(body).suppressed  # Клавиша относится только к активному телу.
    s, p, ids, legs = sample(runner)
    if phase == 'start':
        if not s.suppressed and s.elapsed < report['deploymentEnd'] - 1.e-6:
            assert (p-origin).length() < .001
            if s.field_spent > 0. and len(report['images']) == 2:
                shot(w, 'placing')
            return False
        assert ids and s.suppressed and len(report['images']) == 3
        if p.x > origin.x+2. and s.velocity.length() > 5. and api.swing_slots(runner):
            report.update(inherited=True, onSpeed=s.velocity.length())
            press(w)
            phase, changed = 'resume', now
    elif phase == 'resume':
        assert not s.suppressed
        if now-changed > .35 and s.velocity.length() > 5. and api.swing_slots(runner):
            report.update(offSpeed=s.velocity.length(), offX=p.x)
            press(w)
            phase, changed = 'stride', now
    elif phase == 'stride':
        assert s.suppressed
        if now-changed >= .1 and len(report['images']) == 3:
            shot(w, 'stride')
        if now-changed >= .5 and p.x > report['offX']+2.:
            report.update(unassistedCm=p.x-report['offX'])
            press(w)
            phase, changed = 'restore', now
    else:
        assert phase == 'restore' and not s.suppressed
        if now-changed >= .25 and p.x > report['offX']+2.:
            press(w, 'BackSpace')
            phase = 'back'
    return False


def flight(w, now):
    global phase, mark, top, speed
    s, p, ids, legs = sample(body)
    if phase == 'ready':
        assert not s.suppressed and len(ids) == 12
        goal = u.BeholderMotionGoal()
        goal.center, goal.seconds = p+u.Vector(0, 0, 155), .1
        assert api.request_gait_motion(body, [goal])
        assert str(api.gait_motion(body).method) == 'Levitate'
        phase = 'rise'
    elif phase == 'rise':
        assert str(s.method) == 'Levitate', (s.method, s.elapsed, p)
        if s.reached:
            assert not ids and abs(s.field_force.z-4900.) < .01 and s.velocity.length() < .001
            assert abs(p.z-start.z-155.) < .001
            top, mark = p.z, s.elapsed
            press(w)
            phase = 'fall'
    elif phase == 'fall':
        elapsed = s.elapsed-mark
        assert s.suppressed and not ids and not s.contact_force.length()
        assert abs(s.velocity.z+980.*elapsed) < .01 and abs(p.z-top+490.*elapsed**2) < .01
        if elapsed >= .08:
            speed, mark = s.velocity.z, s.elapsed
            report.update(freeSeconds=elapsed, speed=speed, stopZ=p.z-speed**2/392.)
            press(w)
            phase = 'brake'
    else:
        assert phase == 'brake' and not s.suppressed and not ids and not s.contact_force.length()
        assert abs(s.velocity.z-speed-196.*(s.elapsed-mark)) < .01
        if s.reached:
            assert abs(s.velocity.z) < .001 and abs(p.z-report['stopZ']) < .001
            assert abs(s.field_force.z-4900.) < .01 and report['brakeForce'] > 5879.
            report.update(brakeSeconds=s.elapsed-mark, stopError=abs(p.z-report['stopZ']))
            return True
        assert abs(s.field_force.z-5880.) < .01 and s.velocity.z < 0.
        report.update(brakeForce=s.field_force.z)
    return False


def tick(dt):
    global phase, last, body, start
    try:
        w = editor.get_game_world()
        if phase == 'end':
            if w or level.is_in_play_in_editor():
                return
            u.unregister_slate_post_tick_callback(handle)
            report.update(finalPIE=False, passed='error' not in report, time=last)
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
        if now < .35 or now == last:
            return
        last = now
        assert now < 55., phase
        if phase == 'setup':
            body, = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.Actor)
                     if a.get_actor_label() == 'Beholder_Gait_Demo']
            if not body.get_editor_property('StanceValid') or body.get_editor_property('GaitActive'):
                return
            assert api.gait_motion(body).suppressed
            press(w)
            phase, start = 'enable', body.get_actor_location()
            return
        if phase == 'enable':
            assert not api.gait_motion(body).suppressed
            if case == 'flight' and now-report['keys'][0][0] < 1.:
                assert body.get_editor_property('StanceValid') and not body.get_editor_property('GaitActive')
                return
            phase = 'ready'
        if not (stand if case == 'stand' else flight)(w, now):
            return
    except Exception:
        report.update(error=traceback.format_exc(), failedPhase=phase)
    phase = 'end'
    if level.is_in_play_in_editor():
        level.editor_request_end_play()


u.EditorPythonScripting.set_keep_python_script_alive(True)
handle = u.register_slate_post_tick_callback(tick)
