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
phase = 'boot'
last = -1.
previous = {}
up = u.Vector(0, 0, 1)
zero = u.Vector()
full_course = case in ('course', 'bare')
# На маршруте без поля до 96 000 кадров с чтением всех восьми кистей.
deadline = time.monotonic()+(1550 if case == 'bare' else 1040 if full_course else 635)


def toggle(w):
    entry = u.InputToolsetEntry()
    key = u.Key()
    key.import_text('K')
    entry.key, entry.value = key, u.Vector(1, 0, 0)
    request = u.InputToolsetApplyInputRequest()
    request.world, request.entries = w, [entry]
    player, = [p for p in u.ObjectIterator(u.InputToolset) if not p.get_name().startswith('Default__')]
    assert player.apply_input(request)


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


def observe(w, now):
    global phase, body, origin, mounts, mark, before, previous, last_swing, old, last_change, deck, deck_start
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
        if case in ('fly', 'cut', 'impact'):
            assert api.suppress_telekinesis(body, False)
            goal = u.BeholderMotionGoal()
            goal.center, goal.seconds = origin+up*155., .1
            assert api.request_gait_motion(body, [goal])
            phase = 'rise'
        else:
            if case in ('edge', 'field', 'stepcut', 'ceiling', 'rimcut', 'hang', 'course', 'roll', 'carrier'):
                toggle(w)
                phase = 'enable'
                return False
            stand = {'road': 11, 'bare': 11, 'loss': 9, 'steps': 6, 'trip': 15, 'split': 16, 'drop': 17,
                     'shove': 18, 'view': 5, 'walk': 5, 'rate': 5}[case]
            u.SystemLibrary.execute_console_command(w, 'beholder.Stand '+str(stand))
            phase = 'load'
            return False
    if phase == 'enable':
        assert not api.gait_motion(body).suppressed
        stand = {'edge': 13, 'rimcut': 13, 'field': 5, 'ceiling': 7, 'course': 11,
                 'roll': 10, 'carrier': 5, 'hang': 13, 'stepcut': 5}[case]
        u.SystemLibrary.execute_console_command(w, 'beholder.Stand '+str(stand))
        phase = 'load'
        return False
    if phase == 'load':
        actors = u.GameplayStatics.get_all_actors_with_tag(w, 'BeholderStand')
        if len(actors) != 2:
            assert now < 50.
            return False
        body, = [a for a in actors if a.get_class().get_name() == 'BP_BeholderEight_C']
        origin = body.get_actor_location()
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
    if phase == 'start':
        assert not body.actor_has_tag('StandFailed'), (now, body.get_editor_property('GaitResult'))
        rolling = case == 'roll' and len(api.gait_motion(body).planted_slots) == 4
        if not rolling and not body.get_editor_property('StanceValid'):
            assert now < (200. if case == 'roll' else 55.)
            return False
        phase = 'run'
    s = api.gait_motion(body)
    if not report['frames']:
        mounts = [body.get_editor_property('Driver'+str(i)).get_editor_property('ChildActor')
                  .get_editor_property('Leg7ZLeg').get_editor_property('HeadMount') for i in range(8)]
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
    if (swing != last_swing or not report['rows'] or now-report['rows'][-1][0] >= .25 or
            body.actor_has_tag('StandFailed') or body.actor_has_tag('StandComplete') or
            row[-2:] != report['rows'][-1][-2:]):
        report['rows'].append(row)
    last_swing = swing
    assert not body.actor_has_tag('StandFailed'), row
    if case in ('field', 'edge', 'ceiling', 'course', 'roll', 'carrier'):
        assert not s.suppressed
    if case == 'bare':
        assert s.suppressed and s.field_force.length() == 0.
        assert report.setdefault('fieldImpulse', s.field_impulse.to_tuple()) == s.field_impulse.to_tuple()
    sample(body, s)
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
        assert api.suppress_telekinesis(body, True)
        cut = api.gait_motion(body)
        assert cut.suppressed and not cut.field_spent
        assert cut.velocity == s.velocity and cut.angular_velocity == s.angular_velocity
        assert list(cut.planted_slots) == list(s.planted_slots)
        assert list(cut.hand_velocities) == list(s.hand_velocities)
        assert list(cut.socket_forces) == list(s.socket_forces)
        phase, mark, before = 'rimcut', now, s
    elif phase == 'rimcut':
        if case == 'hang' and (not report.get('rotation') or now-report['rotation'][-1][0] >= .09):
            report.setdefault('rotation', []).append([now, body.get_actor_rotation().to_tuple(),
                s.angular_velocity.to_tuple(), s.socket_forces[4].to_tuple(), list(s.planted_slots)])
        assert s.suppressed and (s.reached or s.elapsed > old_elapsed), row
        assert str(s.method) in ('Swing', 'Inertia', 'Brake'), row
        assert set(before.planted_slots).issubset(s.planted_slots)
        if now-mark >= .15-1.e-6 and 'rim' not in report:
            report['rim'] = [s.elapsed-before.elapsed, (s.velocity-before.velocity).to_tuple(),
                             (s.angular_velocity-before.angular_velocity).to_tuple(), str(s.method)]
            assert (s.velocity-before.velocity).length() > 1.
            if case == 'rimcut':
                return True
        if case == 'hang':
            assert now-mark < 15., row
            if s.reached:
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
    if case in ('cut', 'impact') and phase == 'rise' and not s.planted_slots and max(
            (v-s.velocity).length() for v in s.hand_velocities) > 70. and p.z > 14.:
        before = s
        assert api.suppress_telekinesis(body, True)
        cut = api.gait_motion(body)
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
            assert p.z > -55. and not s.planted_slots
            return True
    elif phase == 'rise' and s.reached:
        assert case == 'fly'
        assert abs(p.z-155.) < .002 and abs(s.field_force.z-5684.) < .002
        assert api.suppress_telekinesis(body, True)
        cut = api.gait_motion(body)
        assert not cut.field_spent and cut.velocity == s.velocity and cut.angular_velocity == s.angular_velocity
        assert list(cut.hand_velocities) == list(s.hand_velocities) and list(cut.socket_forces) == list(s.socket_forces)
        phase, mark = 'fall', s.elapsed
    elif phase == 'fall' and s.elapsed-mark > .08:
        assert abs(s.velocity.z+980.*(s.elapsed-mark)) < .01 and not s.field_spent
        before = s.velocity.z
        assert api.suppress_telekinesis(body, False)
        phase, mark = 'recover', s.elapsed
    elif phase == 'recover':
        if s.reached:
            assert abs(s.velocity.z) < .01 and abs(before+(s.elapsed-mark)*196.) < .02
            assert report['thrust'] > 6820.7
            return True
        report['thrust'] = s.field_force.z
    if phase != 'run':
        return False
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
        if vary and phase == 'run':
            # Только мир изолированного PIE. Меняем именно игровой шаг,
            # в том числе на коротком тормозном участке перед выключением.
            i = report['frames']
            scale = 2.7 if i % 113 == 0 else .92+.31*math.sin(i*2.37)+.19*math.sin(i*.17)
            if 1941.6 < (body.get_actor_location()-origin).x < 1942.3:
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
