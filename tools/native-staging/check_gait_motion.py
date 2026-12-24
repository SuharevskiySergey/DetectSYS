"""Изолированная PIE: команды дерева желаний и непрерывность импульса."""
import json
import math
from pathlib import Path
import time
import traceback

import unreal as u

assert isolated and Path(output).with_name('StrideParity.uproject').is_file()
level = u.get_editor_subsystem(u.LevelEditorSubsystem)
editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
assert not level.is_in_play_in_editor() and not editor.get_game_world()
assert editor.get_editor_world().get_name() == 'Lvl_ThirdPerson'
api = u.BeholderGaitMathLibrary
rows = []
report = dict(case=case, samples=rows, events=[])
restore_at = .08
if case.startswith('fall_'):
    restore_at = int(case.split('_')[1]) / 1000.
    case = 'fall'
if case.startswith('coastloss_'):
    # На свободном ходу захваты отсутствуют, но высота над дорожкой
    # и знак вертикальной скорости меняются на каждом четверть-обороте.
    report['coastAt'] = float(case.split('_')[1])
    case = 'coastloss'
phase = 'boot'
deadline = time.monotonic()+300


def goal(center, seconds, yaw=0., **values):
    g = u.BeholderMotionGoal()
    g.center = center
    g.orientation = u.Rotator(yaw=yaw)
    g.seconds = seconds
    for key, value in values.items():
        setattr(g, key, value)
    return g


def unchanged(f):
    a = api.gait_motion(body)
    p, r = body.get_actor_location(), body.get_actor_rotation()
    assert f(), phase
    b = api.gait_motion(body)
    assert p == body.get_actor_location() and r == body.get_actor_rotation()
    assert a.velocity == b.velocity and a.angular_velocity == b.angular_velocity
    assert a.linear_impulse == b.linear_impulse and a.angular_impulse == b.angular_impulse
    report['events'].append((len(rows), phase, str(b.method), b.selected_goal, b.scheduled_seconds))
    return b


def send(*goals):
    return unchanged(lambda: api.request_gait_motion(body, list(goals)))


def check_limits():
    x, y = u.Vector(1, 0, 0), u.Vector(0, 1, 0)
    for axis, expected in [(x, 4910), (y, 0), (x*math.sqrt(.75)+y*.5, 2455)]:
        for sign in [-1, 1]:
            assert abs(api.gait_force_limit([u.Vector(), x], 1., axis*sign)-expected) < .0001
    assert abs(api.gait_force_limit([u.Vector(), x, u.Vector()], 1., y)-2455) < .0001


def driver(i):
    return body.get_editor_property('Driver'+str(i)).get_editor_property('ChildActor')


def chain(i):
    leg = driver(i).get_editor_property('Leg7ZLeg')
    frame = leg.get_editor_property('LegRoot').get_world_transform()
    return [frame.transform_location(x) for x in leg.get_editor_property('Points')]


def panel(w, pos, size, solid=True):
    actors = u.GameplayStatics.get_all_actors_of_class(w, u.StaticMeshActor)
    item = next(a for a in actors if abs(a.get_actor_location().y+3776.) < .01)
    assert 'UEDPIE_' in item.get_path_name() and item.get_world() == w
    item.set_actor_scale3d(size/100.)
    item.set_actor_location(pos, False, False)
    if solid:
        item.static_mesh_component.set_collision_profile_name('BlockAll')
    return item


def floor_panel(w):
    deck, = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.StaticMeshActor)
             if abs(a.get_actor_location().z-2485) < .01 and abs(a.get_actor_location().y+4200) < .01
             and a.get_actor_scale3d().x > 10.]
    assert 'UEDPIE_' in deck.get_path_name() and deck.get_world() == w
    return deck


def tick(dt):
    global phase, body, start, at, dest, mark, saved, relative, fixture, eye, slot
    try:
        w = editor.get_game_world()
        if phase == 'end':
            if w or level.is_in_play_in_editor():
                return
            u.unregister_slate_post_tick_callback(handle)
            report['finalPIE'] = False
            Path(output).write_text(json.dumps(report))
            u.EditorPythonScripting.set_keep_python_script_alive(False)
            return
        assert time.monotonic() < deadline
        if not w or not u.GameplayStatics.get_game_state(w):
            assert phase == 'boot'
            return
        now = u.GameplayStatics.get_time_seconds(w)
        assert now < 90., phase
        if now < .25:
            return
        if phase == 'boot':
            check_limits()
            actors = {a.get_actor_label(): a for a in u.GameplayStatics.get_all_actors_of_class(w, u.Actor)}
            body = actors['Beholder_Gait_Demo']
            if case in ('edge', 'stride', 'roll', 'material', 'push', 'autoroll', 'hook', 'rail', 'dive',
                        'climb', 'touchdown', 'fracture', 'block', 'side', 'charge', 'rescueeye', 'void',
                        'coastloss', 'idle', 'freehit', 'blockedfall', 'autobrake'):
                actors['Beholder_Gait_Demo_Controller'].call_method('StopDemo', (1,))
                u.SystemLibrary.execute_console_command(w, 'beholder.Stand '+str(dict(edge=13, climb=13, roll=10, coastloss=10).get(case, 5)))
                phase = 'find'
                return
            phase = 'ready'
        if phase == 'find':
            tagged = u.GameplayStatics.get_all_actors_with_tag(w, 'BeholderStand')
            if len(tagged) != 2:
                return
            body, _ = sorted(tagged, key=lambda a: 'Navigator' in a.get_name())
            phase = 'ready'
            start = body.get_actor_location()
            if case in ('fracture', 'idle'):
                fixture = panel(w, start+u.Vector(-98, -98, -106), u.Vector(122, 122, 6))
            if case == 'side':
                deck = floor_panel(w)
                deck.set_actor_scale3d(u.Vector(38, 38, .2))
                deck.set_actor_location(start+u.Vector(0, 0, -115), False, False)
            if case in ('hook', 'rail', 'dive'):
                start = body.get_actor_location()
                props = u.GameplayStatics.get_all_actors_of_class(w, u.StaticMeshActor)
                panels = [a for a in props if abs((a.get_actor_location()-start).y-424.) < .01]
                for side, fixture in zip((-1, 1), panels):
                    assert 'UEDPIE_' in fixture.get_path_name() and fixture.get_world() == w
                    wall = case == 'rail'
                    fixture.set_actor_scale3d(u.Vector(6, .2, 3) if wall else u.Vector(6, 6, .2))
                    fixture.set_actor_location(start+(u.Vector(0, side*148, 220) if wall
                                                       else u.Vector(0, 0, 298)), False, False)
                    fixture.static_mesh_component.set_editor_property('component_tags', ['BeholderPierce=3'])
                    fixture.static_mesh_component.set_collision_profile_name('BlockAll')
                    if not wall:
                        break
                assert len(panels) >= 2
            if case in ('material', 'push'):
                fixture = floor_panel(w)
                assert not api.knows_support(body, fixture)
                if case == 'material':
                    fixture.static_mesh_component.set_editor_property('component_tags', ['BeholderStrengthN=850'])
                phase = 'unseen'
        p, r = body.get_actor_location(), body.get_actor_rotation()
        s = api.gait_motion(body)
        ids, tips, _, forces = api.claw_contacts(body)
        v, spin, t = s.velocity, s.angular_velocity, s.elapsed
        if phase == 'unseen':
            if not api.knows_support(body, fixture):
                assert not ids
                report['unseen'] = t
                return
            assert len(ids) == 12 and 'unseen' in report
            report['touch'] = t
            at = t
            report['loads'] = [f.length() for f in s.socket_forces]
            assert abs(sum(f.z for f in s.socket_forces)+s.field_force.z-4900.) < .01
            if case == 'material':
                assert 849.99 <= max(report['loads']) <= 850.001 and s.field_force.z >= 1499.
                phase = 'passed'
            else:
                mesh = fixture.static_mesh_component
                mesh.set_editor_property('component_tags', ['BeholderPushable'])
                mesh.set_enable_gravity(False)
                mesh.set_linear_damping(0.)
                mesh.set_simulate_physics(True)
                mesh.set_mass_override_in_kg('None', 5000., True)
                assert mesh.is_simulating_physics()
                at, saved = t, s
                dest = p+u.Vector(0, 0, 3)
                assert str(send(goal(dest, 1.)).method) == 'Stance'
                phase = 'impulse'
                return
        if phase == 'impulse':
            z = fixture.static_mesh_component.get_physics_linear_velocity().z
            if z >= -.0001 and t-at < .25:
                report['kick'] = [t-at, v.z, (s.field_impulse-saved.field_impulse).z]
                return
            # После первого перемещения инерционная площадка принимает
            # последнюю очередь импульсов. Дождаться двух равных измерений.
            previous = report.get('plateVelocity')
            report['plateVelocity'] = z
            assert z < -.0001 and not ids, (z, ids)
            if previous is None or abs(previous-z) > .000001:
                assert now < 6.
                return
            # Chaos принимает накопленные импульсы на следующем шаге.
            # До сдвига это четыре симметричных захвата одной площадки.
            elapsed, vz, field = report['kick']
            total = 4900.*elapsed+5.*(vz-saved.velocity.z)
            delivered = fixture.static_mesh_component.get_mass()*z*.01
            report['impulseError'] = abs(delivered+total-field)
            assert report['impulseError'] < .01, (delivered, total, field)
            phase = 'passed'
        if phase == 'ready':
            if case == 'stride':
                if not api.swing_slots(body) or v.length() < 5.:
                    return
            elif case == 'coastloss':
                if p.x-start.x < report.get('coastAt', 0.) or v.x < 70. or ids or not all(
                        (chain(i)[-1]-chain(i)[0]).length() < .01 for i in range(8)):
                    return
            elif case in ('edge', 'roll'):
                if abs(spin.y) < .25 or (case == 'edge' and p.z < 2500.):
                    return
            elif len(ids) != 12 or body.get_editor_property('GaitActive'):
                return
            start, at = p, t
            report['initial'] = [p.to_tuple(), v.to_tuple(), spin.to_tuple(), r.to_tuple()]
            if case in ('autoroll', 'autobrake'):
                dest = p+u.Vector(1350, 0, 0)
                assert str(send(goal(dest, 10.)).method) == 'Roll'
            elif case == 'side':
                dest = p+u.Vector(0, 1350, 0)
                assert str(send(goal(dest, 10.)).method) == 'Roll'
            elif case == 'climb':
                dest = p-u.Vector(0, 0, 234)
                assert str(send(goal(dest, 2., stealth=True)).method) == 'Climb'
            elif case == 'touchdown':
                assert str(send(goal(p+u.Vector(0, 0, 65), 2.5, velocity=u.Vector(8,0,0))).method) == 'Levitate'
            elif case in ('fracture', 'idle'):
                slot, = set(i for i, pt in zip(ids, tips) if abs(pt.z-p.z+103.) < .1)
                assert api.knows_support(body, fixture)
                if case == 'idle':
                    fixture.set_actor_enable_collision(False)
                    mark = t
                    phase = 'broken'
                    return
                assert str(send(goal(p+u.Vector(4, 0, 0), 1.)).method) == 'Stance'
            elif case == 'block':
                assert str(send(goal(p+u.Vector(104, 0, 0), 1., stealth=True)).method) == 'Walk'
            elif case in ('charge', 'rescueeye', 'freehit'):
                eye = api.eye_control(body)
                root = driver(1).get_editor_property('Leg7ZLeg').get_editor_property('LegRoot')
                frame = root.get_world_transform()
                fixture = panel(w, frame.transform_location(u.Vector(550,0,0)), u.Vector(1,1,1), False)
                fixture.set_actor_rotation(root.get_world_rotation(), False)
                assert body.call_method('AimLimb', (1, fixture, 2.))
            elif case in ('jump', 'redirect'):
                dest = p+u.Vector(65, 0, 0)
                assert str(send(goal(dest, 1., jump=True)).method) == 'Jump'
            elif case in ('walk', 'suppress'):
                dest = p+u.Vector(104, 0, 0)
                assert str(send(goal(dest, 1., stealth=True)).method) == 'Walk'
            elif case == 'relative':
                fixture = u.GameplayStatics.get_all_actors_of_class(w, u.SpectatorPawn)[0]
                assert 'UEDPIE_' in fixture.get_path_name()
                fixture.set_actor_location_and_rotation(p+u.Vector(35, 0, 85), u.Rotator(), False, False)
                relative = u.Vector(-35, 0, 0)
                dest = p+u.Vector(0, 0, 85)
                send(goal(dest, 4., priority=1), goal(relative, 3., reference=fixture, priority=2))
            elif case == 'limits':
                dest = p+u.Vector(0, 0, 165)
                read_limit = u.SystemLibrary.get_console_variable_float_value
                report['caps'] = [100.*read_limit('beholder.MaxLevitationSpeed'), read_limit('beholder.MaxAngularSpeed')]
                assert math.dist(report['caps'], [85., 5.]) < .001
                state = send(goal(dest, .1, angular_velocity=u.Vector(0, 0, 5.1), priority=3),
                             goal(dest, .1, velocity=u.Vector(0, 0, 86.), priority=2), goal(dest, .1))
                assert state.selected_goal == 2 and state.scheduled_seconds > 165./85.
            elif case == 'coastloss':
                assert spin.length() > 1.
                changed = unchanged(lambda: api.suppress_telekinesis(body, True))
                assert changed.suppressed and not changed.field_spent
            elif case == 'partial':
                assert s.socket_forces[0].length() > 500.
                changed = unchanged(lambda: api.set_gait_leg_health(body, 0, .05))
                assert 0. < changed.socket_forces[0].length() <= 245.501
                assert str(send(goal(start+u.Vector(5, 0, 0), .5)).method) == 'Stance'
            elif case == 'damage':
                unchanged(lambda: api.suppress_telekinesis(body, True))
                assert api.gait_motion(body).field_spent == 0.
                unchanged(lambda: api.suppress_telekinesis(body, False))
                unchanged(lambda: api.set_gait_leg_health(body, 0, 0.))
                assert 0 not in api.claw_contacts(body)[0]
            elif case == 'drift':
                dest = p+u.Vector(0, 0, 155)
                assert str(send(goal(dest, 4., velocity=u.Vector(0, 6, 0),
                                     angular_velocity=u.Vector(0, 0, .18))).method) == 'Levitate'
            elif case in ('fall', 'land', 'hook', 'rail', 'dive', 'late', 'spare', 'two', 'void', 'low', 'shell', 'blockedfall'):
                if case in ('spare', 'two'):
                    unchanged(lambda: api.set_gait_leg_health(body, 0, 0.))
                if case == 'two':
                    unchanged(lambda: api.set_gait_leg_health(body, 6, 0.))
                dest = p+u.Vector(0, 0, -42 if case == 'low' else 55 if case in ('land', 'spare', 'two', 'late') else 155)
                assert str(send(goal(dest, .1)).method) == 'Levitate'
            elif case == 'switch':
                dest = p+u.Vector(75, 0, 70)
                state = send(goal(p-u.Vector(0, 0, 500), .1, priority=10),
                             goal(dest, .1, 42., priority=3), goal(p, 2.))
                assert state.selected_goal == 1 and state.scheduled_seconds > .1
            elif case in ('edge', 'stride', 'roll'):
                dest = p+u.Vector(110 if case == 'edge' else 0, 0, 100)
                assert str(send(goal(dest, 3., r.yaw)).method) == 'Levitate'
            else:
                raise ValueError(case)
            phase = case
            return
        rows.append(dict(t=t-at, pos=p.to_tuple(), rot=r.to_tuple(), v=v.to_tuple(), spin=spin.to_tuple(),
                         field=s.field_force.to_tuple(), torque=s.field_torque.to_tuple(), spent=s.field_spent,
                         contacts=list(ids), method=str(s.method), phase=phase, reached=s.reached,
                         status=body.get_editor_property('GaitResult')))
        assert (s.linear_impulse-v*5.).length() < .005 and (s.angular_impulse-spin*50.).length() < .005
        assert 0. <= s.field_spent <= (0. if s.suppressed else 5880.00001)
        a, b = s.field_positive, s.field_negative
        assert abs(s.field_spent-a.length()-b.length()) < .001
        assert (a+b-s.field_force).length() < .001
        if s.field_spent:
            assert abs(s.field_arm.length()-.5) < 1.e-8
            arm, diff = s.field_arm.to_tuple(), (a-b).to_tuple()
            couple = [arm[i-2]*diff[i-1]-arm[i-1]*diff[i-2] for i in range(3)]
            assert math.dist(couple, s.field_torque.to_tuple()) < .001
        assert spin.length() <= 5.00001
        for i, f in enumerate(s.socket_forces):
            assert f.length() <= s.leg_limits[i]+.001 <= 4910.0011
            assert (sum((force*4900 for k, force in zip(ids, forces) if k == i), u.Vector())-f).length() < .001
        if case == 'suppress' and phase == 'walk':
            assert s.suppressed and not s.field_spent and str(s.method) in ('Walk', 'Stance')
            assert len(ids) in (9, 12)
        if phase in ('autoroll', 'side', 'autobrake') and spin.length() > .5 and str(s.method) == 'Roll':
            control = api.eye_control(body)
            assert not control.is_antimagic_active()
            assert not control.charging_count()
            report['spin'] = max(report.get('spin', 0.), spin.length())
        if phase == 'autobrake' and p.x-start.x >= 170. and not ids:
            assert str(s.method) == 'Roll' and v.x > 70. and spin.length() > 1.
            fixture = panel(w, p+u.Vector(190., 0., 45.), u.Vector(30., 800., 200.))
            center, extent = fixture.get_actor_bounds(True)
            assert abs(center.x-extent.x-p.x-175.) < .01
            mark, saved = t, p
            phase = 'brake_roll'
        elif phase == 'brake_roll':
            assert str(s.method) in ('Roll', 'Brake') and t-mark < 4.
            assert p.x+50. < saved.x+175. and p.z >= start.z-55.01
            if spin.length() > .001:
                assert not api.eye_control(body).is_antimagic_active()
            if str(s.method) == 'Brake':
                report.setdefault('brakeAt', [p.x-saved.x, t-mark, v.length(), spin.length()])
                assert s.selected_goal == -1
                if s.reached:
                    assert v.length() < .001 and spin.length() < .001
                    assert p.x-saved.x > report['brakeAt'][0] and report['brakeAt'][2] > 1.
                    report['runout'] = [p.x-saved.x, t-mark]
                    phase = 'passed'
        elif phase == 'switch' and v.x > 10 and spin.z > .1:
            saved = p
            dest = start+u.Vector(-45, 0, 60)
            send(goal(dest, .25, -35., velocity=u.Vector(-12, 0, 0), angular_velocity=u.Vector(0, 0, -.1)))
            phase = 'reverse'
        elif phase == 'reverse':
            if p.x > saved.x+.1:
                report['inertia'] = True
            if s.reached:
                assert report['inertia'] and (p-dest).length() < .001 and abs(r.yaw+35.) < .001
                assert (v-u.Vector(-12, 0, 0)).length() < .001 and abs(spin.z+.1) < .0001
                phase = 'coast'
        elif phase == 'coast' and p.x < dest.x-.05:
            assert r.yaw < -35.
            phase = 'passed'
        elif phase in ('fall', 'land', 'hook', 'rail', 'dive', 'late', 'spare', 'two', 'void', 'low', 'shell', 'drift', 'blockedfall') and s.reached:
            if case == 'drift':
                assert not ids and (v-u.Vector(0, 6, 0)).length() < .001 and abs(spin.z-.18) < .001
            else:
                assert not ids and abs(s.field_force.z-4900.) < .01 and v.length() < .001
            mark = t
            if case in ('void', 'blockedfall'):
                floor_panel(w).set_actor_enable_collision(False)
            if case in ('shell', 'drift'):
                # Высота арены отличается от высоты стойки на ходовых стендах.
                floor = u.SystemLibrary.line_trace_single(w, p, p-u.Vector(0, 0, 600),
                    u.TraceTypeQuery.ECC_VISIBILITY, False, [body, *body.get_all_child_actors(True)],
                    u.DrawDebugTrace.NONE, True)
                assert floor and floor.to_tuple()[7].z > .999
                report['deckZ'] = floor.to_tuple()[4].z
                for i in range(5):
                    unchanged(lambda: api.set_gait_leg_health(body, i, 0.))
                assert api.gait_motion(body).neutralized
            unchanged(lambda: api.suppress_telekinesis(body, True))
            phase = 'impact' if case in ('shell', 'drift') else 'drop'
        elif phase == 'impact':
            # Нет четвёрки для посадки. До дорожки сохраняется баллистика,
            # затем нормаль должна погасить импульс без фиктивного захвата.
            height = p.z-report['deckZ']
            assert s.neutralized and s.suppressed and height >= 50. and not ids and not s.field_spent
            assert all(f.length() == 0. for f in s.socket_forces)
            if height > 50.21:
                assert not s.contact_force.length() and not s.reached
                assert abs(v.z+980.*(t-mark)) < .01 and abs(p.z-dest.z+490.*(t-mark)**2) < .01
                if case == 'drift':
                    assert abs(v.y-6.) < .001 and abs(spin.z-.18) < .001
                    assert abs(p.y-dest.y-6.*(t-mark)) < .001
                report['speedBeforeImpact'] = -v.z
            elif case == 'drift':
                ground = s.contact_force
                assert ground.z >= 0. and math.hypot(ground.x, ground.y) <= .65*ground.z+.001
                if not s.reached and ground.z > 0. and v.y > .1 and spin.x < -.001:
                    report.setdefault('runout', [p.y, v.y, spin.x, spin.z])
            if s.reached:
                assert report['speedBeforeImpact'] > 200. and height <= 50.21
                if case == 'drift':
                    assert p.y > report['runout'][0]+.1 and abs(r.yaw) > 6.
                assert (s.contact_force-u.Vector(0,0,4900)).length() < .01
                assert v.length() < .001 and spin.length() < .001
                assert not api.request_gait_motion(body, [goal(p+u.Vector(4,0,0), 1.)])
                report.update(height=height, normal=s.contact_force.z)
                phase = 'passed'
        elif phase == 'drop':
            if not ids:
                assert abs(v.z+980.*(t-mark)) < .01 and abs(p.z-dest.z+490.*(t-mark)**2) < .01
            if case == 'blockedfall' and t-mark >= .08:
                assert not ids and v.z < -70.
                # Временно закрыть даже самый короткий проверяемый участок.
                # Пока объём занят, не изобретать опору или импульс. После
                # освобождения падение должно продолжиться без новой команды.
                fixture = panel(w, p, u.Vector(12, 12, 12))
                saved = (t, p, v, spin)
                report['blockedFrames'] = 0
                phase = 'pinned'
            elif case == 'late' and t-mark >= .18:
                assert not ids and v.z < -160.
                changed = unchanged(lambda: api.suppress_telekinesis(body, False))
                assert abs(changed.field_force.z-5880.) < .01
                phase = 'catch'
            elif (case == 'fall' and t-mark >= restore_at) or (case == 'void' and t-mark >= .48):
                assert not ids and v.z <= -980.*restore_at+.01
                report.update(freeSeconds=t-mark, restoreSpeed=v.z, stopZ=p.z-v.z*v.z/392.)
                mark, saved = t, v
                changed = unchanged(lambda: api.suppress_telekinesis(body, False))
                assert abs(changed.field_force.z-5880.) < .01 and not changed.contact_force.length()
                phase = 'brake'
            elif case in ('land', 'spare', 'two', 'low') and ids:
                assert len(ids) == 12 and v.z < 0
                if case == 'spare':
                    assert 0 not in ids and any(k % 2 for k in ids)
                if case == 'two':
                    assert not set(ids).intersection({0,6}) and len({k for k in ids if k % 2}) >= 2
                phase = 'catch'
            elif case in ('hook', 'rail', 'dive') and ids:
                assert v.z < 0. and len(ids) == 12 and all(i % 2 for i in ids)
                assert str(s.method) == 'Catch'
                phase = 'hooked'
        elif phase in ('pinned', 'released'):
            assert not ids and s.suppressed and not s.field_spent and not s.contact_force.length()
            assert not s.reached and not any(f.length() for f in s.socket_forces)
            if phase == 'pinned':
                assert str(s.method) == 'Blocked' and (t, p, v, spin) == saved
                report['blockedFrames'] += 1
                if report['blockedFrames'] == 2:
                    fixture.set_actor_enable_collision(False)
                    report['releasedAt'] = now
                    phase = 'released'
            else:
                assert now-report['releasedAt'] < .4, 'Падение не возобновилось'
                if t > saved[0]:
                    assert abs(v.z+980.*(t-mark)) < .01 and abs(p.z-dest.z+490.*(t-mark)**2) < .01
                    report.update(resumedAfter=now-report['releasedAt'], restoreSpeed=v.z,
                                  stopZ=p.z-v.z*v.z/392.)
                    mark, saved = t, v
                    assert abs(unchanged(lambda: api.suppress_telekinesis(body, False)).field_force.z-5880.) < .01
                    phase = 'brake'
        elif phase == 'hooked' and s.reached:
            assert p.z > start.z+80 and len(ids) == 12 and v.length() < .001
            if case == 'dive':
                unchanged(lambda: api.suppress_telekinesis(body, False))
                assert str(send(goal(start, .1, drop=True)).method) == 'Drop'
                phase = 'dive_down'
            else:
                phase = 'passed'
        elif phase == 'dive_down':
            if not ids:
                if s.field_force.z < -5879.99:
                    report['down'] = True
                elif s.field_force.z > 5879.99 and v.z < 0.:
                    report['up'] = True
            if len(ids) == 9 and v.z < -1.:
                report['triangle'] = True
            if s.reached:
                assert report['down'] and report['up'] and report['triangle']
                assert len(ids) == 12 and (p-start).length() < .001 and v.length() < .001
                phase = 'passed'
        elif phase == 'brake':
            # На этом стенде интервал заведомо короче кадра при 20 Гц.
            # Откат публикации позы не должен скрыться за верным итогом.
            assert rows[-1]['t'] > rows[-2]['t'], rows[-2:]
            assert not ids and not s.contact_force.length()
            assert abs(v.z-saved.z-196.*(t-mark)) < .01
            if v.z < -.01:
                assert abs(s.field_force.z-5880.) < .01
            else:
                assert s.reached and abs(t-mark+saved.z/196.) < .001
                assert abs(p.z-report['stopZ']) < .001 and abs(s.field_force.z-4900.) < .01
                report.update(brakeSeconds=t-mark, stopError=abs(p.z-report['stopZ']))
                phase = 'passed'
        elif phase == 'catch' and len(ids) == 12 and s.reached:
            assert v.length() < .001 and all(abs(p.z-point.z-105.) < .01 for point in tips)
            assert min(row['pos'][2] for row in rows) < max(row['pos'][2] for row in rows if row['contacts'])-1.
            phase = 'passed'
        elif phase == 'coastloss':
            assert s.suppressed and p.z >= 2545.
            assert not api.eye_control(body).is_antimagic_active() or spin.length() < .001
            ground = s.contact_force
            assert ground.z >= 0. and math.hypot(ground.x, ground.y) <= .65*ground.z+.001
            if not ids and not ground.length():
                assert all(f.length() == 0. for f in s.socket_forces)
            report['maxGroundN'] = max(report.get('maxGroundN', 0.), ground.length())
            report['maxSocketN'] = max(report.get('maxSocketN', 0.), *(f.length() for f in s.socket_forces))
            report['minClearanceCm'] = min(report.get('minClearanceCm', 1.e6), p.z-2545.)
            if s.reached:
                assert p.x > start.x+1. and v.length() < .001 and spin.length() < .001 and len(ids) == 12
                phase = 'passed'
        elif phase == 'partial':
            assert s.socket_forces[0].length() <= 245.501 and len(ids) == 12
            if s.reached:
                assert (p-start-u.Vector(5,0,0)).length() < .001
                phase = 'passed'
        elif phase == 'damage' and s.reached:
            leg = body.get_editor_property('Driver0').get_editor_property('ChildActor').get_editor_property('Leg7ZLeg')
            assert all(pt == u.Vector() for pt in leg.get_editor_property('Points'))
            for i in (1, 3, 5, 7):
                unchanged(lambda: api.set_gait_leg_health(body, i, 0.))
            assert api.gait_motion(body).neutralized and not api.request_gait_motion(body, [goal(p+u.Vector(4,0,0), 1.)])
            phase = 'passed'
        elif phase == 'redirect' and not ids and v.z < 35.:
            assert s.field_spent == 0.
            dest = p+u.Vector(-6, 0, 95)
            assert str(send(goal(dest, 3.)).method) == 'Levitate'
            phase = 'airturn'
        elif phase == 'suppress' and api.swing_slots(body) and v.length() > 5.:
            assert s.field_spent > 0.
            changed = unchanged(lambda: api.suppress_telekinesis(body, True))
            assert changed.field_spent == 0. and changed.method == s.method
            phase = 'walk'
        elif phase == 'jump':
            if not ids:
                assert s.field_spent == 0.
                report.setdefault('flight', [t, v.z])
                assert abs(v.z-report['flight'][1]+980.*(t-report['flight'][0])) < .01
            if s.reached:
                assert 'flight' in report and len(ids)==12 and (p-dest).length() < .001
                phase = 'passed'
        elif phase == 'freehit' and not driver(1).get_editor_property('Leg7ZRunning'):
            assert eye.read_eye(1).extended
            unchanged(lambda: api.set_gait_leg_health(body, 1, 0.))
            phase = 'damaged'
        elif phase == 'damaged' and s.reached:
            assert all((pt-chain(1)[0]).length() < .001 for pt in chain(1))
            assert not s.socket_forces[1].length() and len(ids) == 12
            phase = 'passed'
        elif phase in ('charge', 'rescueeye') and not driver(1).get_editor_property('Leg7ZRunning'):
            assert eye.read_eye(1).extended
            ray = eye.read_eye(1)
            fixture.set_actor_location(ray.origin+ray.axis*210., False, False)
            eye.set_antimagic(False, p, ray.axis)
            assert eye.observe(1, [fixture])
            phase = 'aim'
        elif phase == 'aim' and eye.read_eye(1).visible:
            assert eye.charge_beam(1, 2., .4) and eye.charging_count() == 1
            if case == 'rescueeye':
                roof = panel(w, p+u.Vector(0,0,152), u.Vector(600,600,20))
                roof.static_mesh_component.set_editor_property('component_tags', ['BeholderPierce=3'])
                floor_panel(w).set_actor_enable_collision(False)
                assert str(unchanged(lambda: api.suppress_telekinesis(body, True)).method) == 'Catch'
            else:
                dest = p+u.Vector(0, 0, 80)
                assert str(send(goal(dest, 1.)).method) == 'Levitate'
            assert not eye.charging_count()
            phase = 'rescue'
        elif phase == 'rescue':
            assert not eye.charging_count() and not eye.read_eye(1).shots
            if s.reached:
                if case == 'rescueeye':
                    assert set(ids) == {1,3,5,7} and eye.read_eye(1).role == u.BeholderLimbRole.SUPPORT
                else:
                    assert not eye.read_eye(1).extended and (p-dest).length() < .001
                phase = 'passed'
        elif phase == 'fracture' and v.x > 1.:
            assert slot in ids
            fixture.set_actor_enable_collision(False)
            mark = t
            phase = 'broken'
        elif phase == 'broken':
            if not s.reached:
                assert slot not in ids and len(ids) == 9 and s.socket_forces[slot].length() == 0.
                report['held'] = True
            assert abs(sum(f.z for f in s.socket_forces)+s.field_force.z-4900.) < .1
            if s.reached:
                assert report['held'] and str(s.method) == 'Replant' and len(ids) == 12
                assert all(abs(pt.z-start.z+105.) < .01 for pt in tips)
                assert v.length() < .001 and t > mark and spin.length() < .00001
                phase = 'passed'
        elif phase == 'block' and api.swing_slots(body) and v.x > 1.:
            slot, = api.swing_slots(body)
            pts = chain(slot)
            saved = pts[-1]
            fixture = panel(w, pts[28]+u.Vector(10., 0, 0), u.Vector(3, 3, 3))
            report.update(obstruction=fixture.get_actor_location().to_tuple(), slot=slot)
            phase = 'withdraw'
        elif phase == 'withdraw':
            if str(s.method) == 'Withdraw':
                assert slot not in ids and len(ids) == 9
                if s.reached:
                    pts = chain(slot)
                    assert max((pt-pts[0]).length() for pt in pts) < .001
                    assert (saved-pts[-1]).length() > 20. and v.length() < .001
                    phase = 'passed'
        elif phase == 'touchdown' and s.reached:
            assert v.x > 7.9 and not ids
            dest = start+u.Vector(45,0,0)
            assert str(send(goal(dest, 2., stealth=True)).method) == 'Land'
            phase = 'settled'
        elif phase in ('settled', 'climb') and s.reached:
            assert (p-dest).length() < .001 and v.length() < .001 and len(ids)==12
            assert set(ids) == ({1,3,5,7} if case == 'climb' else {0,2,4,6})
            phase = 'passed'
        elif phase in ('limits', 'yawcap'):
            assert str(s.method) == 'Levitate' and v.length() <= report['caps'][0]+.001
            assert spin.length() <= report['caps'][1]+.00001
            report['peak'] = max(report.get('peak', 0.), v.length())
            report['spin'] = max(report.get('spin', 0.), spin.length())
            if s.reached:
                assert (p-dest).length() < .001 and v.length() < .001 and spin.length() < .0001
                if phase == 'limits':
                    assert report['peak'] > 60. and not ids
                    assert send(goal(dest, .1, 168.)).scheduled_seconds > .1
                    phase = 'yawcap'
                else:
                    assert report['spin'] > 3. and abs(r.yaw-168.) < .001
                    phase = 'passed'
        elif phase == 'relative' and t-at > .55:
            assert s.selected_goal == 1
            fixture.set_actor_location_and_rotation(fixture.get_actor_location()+u.Vector(18, 0, 0),
                                                    u.Rotator(yaw=35), False, False)
            dest = fixture.get_actor_transform().transform_location(relative)
            phase = 'follow'
        elif phase in ('walk', 'edge', 'stride', 'roll', 'follow', 'airturn', 'autoroll', 'side') and s.reached:
            assert (p-dest).length() < .001 and v.length() < .001
            if phase == 'follow':
                assert abs(r.yaw-35.) < .001
            if phase in ('autoroll','side'):
                assert report['spin'] > 1.
            else:
                assert len(ids) == (12 if phase == 'walk' else 0)
            phase = 'passed'
        if phase == 'passed':
            report['passed'] = True
            phase = 'end'
            level.editor_request_end_play()
        else:
            assert rows[-1]['status'] >= 0 and now < 60., phase
    except Exception:
        report['error'] = traceback.format_exc()
        phase = 'end'
        if level.is_in_play_in_editor():
            level.editor_request_end_play()


u.EditorPythonScripting.set_keep_python_script_alive(True)
handle = u.register_slate_post_tick_callback(tick)
level.editor_request_begin_play()
