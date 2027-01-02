"""Масса и отдача на самом BP_BeholderEight, отдельный проект StrideParity."""
import json
import math
import time
import traceback
from pathlib import Path

import unreal as u


home = Path(u.Paths.convert_relative_path_to_full(u.Paths.project_dir())).resolve()
assert home == Path(__file__).resolve().parent and (home/'StrideParity.uproject').is_file()
previous_series = set((home/'Saved').glob('GaitFrames-*.csv'))
editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
level = u.get_editor_subsystem(u.LevelEditorSubsystem)
assert not editor.get_game_world() and not level.is_in_play_in_editor()
api = u.BeholderGaitMathLibrary
vary = case == 'jitter'
report = dict(case=case, rows=[], slip=0., rate=0., swings=0, recoil=0., headSpeed=0., frames=0,
               coupled=0, images=[], fieldPeak=0., repeats=0, worstDelay=0., stalled={}, tension=0.)
if case == 'courseshift':
    case = 'course'
walk_starts = {'walklink': (-1870., 0., 105.), 'walklane': (1058., 0., 0.), 'walkgrade': (3990., 0., 0.)}
if case in walk_starts:
    case = 'bare'
if case in ('roadvary', 'roadpairs', 'roadview', 'roadwalk', 'roadwalklate', 'roadslow', 'roadnormal'):
    case = 'road'
walk_targets = {'level80': 80., 'level220': 220., 'duck': 880., 'ledge55': 680.}
if case in walk_targets:
    case = 'walk'
detour = case in ('farwall', 'farswap', 'farmirror')
if detour:
    case = 'walk'
steering = case in ('cornerface', 'cornermirror', 'cornerfield', 'cornerflip', 'cornerfixed', 'cornerlate',
                    'cornerdeny', 'cornerweak', 'cornerfollow', 'cornerhard', 'cornerlook', 'cornerslow',
                    'cornercross', 'cornerlimit', 'cornerend', 'cornerendweak', 'cornertight', 'cornertired',
                    'cornercommit')
turn_order = case in ('ordertwist', 'ordermirror')
switching = case in ('switchlift', 'switchload', 'switchblocked', 'switchfield', 'switchbrake')
if steering or switching:
    case = 'corner'
plate = case in ('edge', 'bareedge', 'edgevary', 'bareedgevary', 'edgerealview', 'bareedgerealview',
                 'edgecut', 'bareedgestop', 'edgeback', 'bareedgequietrealview', 'edgequietrealview')
if plate:
    case = 'bareedge' if case.startswith('bare') else 'edge'
corner_block = case in ('block', 'blocktwo', 'blockside', 'blockyaw', 'blockfield', 'blockview', 'blockshift', 'blockhook',
                        'blocktwofield', 'blockguard', 'blockthreshold', 'blocktwoview', 'blockvary', 'blockvaryfield')
if corner_block:
    case = 'blockfield' if case.endswith('field') else 'block'
if case in ('trailblock', 'trailblockfield'):
    case = 'bare' if case == 'trailblock' else 'course'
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
stride_loss = case in ('trailgrip', 'trailfree')
yaw_cut = case in ('trailyaw', 'trailback', 'trailreset', 'trailsecond')
trail_exit = case in ('trailplain', 'trailclock', 'trailedge')
trail_cut = stride_loss or yaw_cut or trail_exit or case in ('trailcuts', 'trailslow', 'trailpace', 'trailauto', 'trailctrl',
                     'trailloss', 'traillean', 'trailhand')
if trail_cut:
    case = 'bare'
live_block = case == 'liveblock'
if live_block:
    case = 'walk'
standup = case in ('getup', 'inverted', 'sideways', 'leanfall', 'limping', 'faultleg', 'returnfall',
                   'latefield', 'midfall', 'getupview', 'fallbackfall', 'unreachable', 'obstruct', 'jam', 'openfall')
if standup:
    case = 'impact'
gap_fault = case in ('gaprecover', 'gappair', 'gapthree', 'gapdamp')
vines = case.startswith('vine')
reach_from_hook = case in ('vinecatchone', 'vinecatchtwo', 'vinecatchblock', 'vinecatchcut', 'vinecatchweak')
anchor_turn = reach_from_hook or case in ('vineone', 'vinepair')
jumping = case.startswith('jump')
bounding = case.startswith('bound')
gap_sizes = (350, 400, 450, 500, 600)
bound_tests = {'bounddiagonal': 26, 'boundside': 27, 'boundback': 28, 'boundoblique': 29,
               'boundcurve': 30, 'boundhigh': 31, 'boundstance': 32, 'boundstep': 43,
               'boundlevels': 44, 'boundfifty': 45, 'boundbars': 46, 'boundgaps': 47,
               'boundlink': 48, 'boundturn': 49, 'boundpace': 50, 'boundfleet': 51,
               'boundchange': 51, 'boundstop': 50}
trigger_cm = {'boundearly': 1.6, 'boundlate': 6., 'boundfoot6': 9., 'boundfour': 15.,
              'boundfoot2': 18., 'boundfoot4': 24., 'bounddecline': 9.}
bound_tests.update(dict.fromkeys(trigger_cm, 49))
for name, first in [('boundraised', 33), ('boundrun', 38)]:
    bound_tests.update({name+str(gap): first+i for i, gap in enumerate(gap_sizes)})
bound_test = bound_tests.get(case.removesuffix('view').removesuffix('normal'))
linked = bound_test in (48, 49)
striding = bound_test in (50, 51)
run_up = bound_test is not None and 38 <= bound_test <= 42
series_only = case.startswith('boundseries') or bound_test in (30, 44, 45, 46, 47) or run_up or striding
refusal = case in ('boundblock', 'boundweak', 'boundlost') or bound_test in (35, 36, 37, 42)
hook_jump = case in ('jumpceiling', 'jumpwall', 'jumplost', 'jumpweak')
on_approach = case in ('vinedelay', 'vineturnoff', 'vineabort', 'vinefuture', 'vinenew', 'vineswap')
redirecting = case in ('vineredirect', 'vineup', 'vineturn', 'vinerelay')
realtime = case in ('vinerealview', 'gaprealview')
moving_clock = case in ('gapfieldvary', 'vinefieldvary')
bridge = vines or gap_fault or realtime or moving_clock or case in ('gap', 'gapfield', 'gapvary', 'gaprest', 'gapview', 'gapcut', 'gapstart', 'gapfast')
if bridge:
    case = 'gapfield' if anchor_turn or moving_clock or case in ('gapfield', 'gapcut', 'gapfast', 'gapdamp', 'vinefield', 'vinecut', 'vineturnoff') else 'gap'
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


def handover(a, b, remaining=None):
    assert a.elapsed == b.elapsed and a.velocity == b.velocity and a.angular_velocity == b.angular_velocity
    assert a.linear_impulse == b.linear_impulse and a.angular_impulse == b.angular_impulse
    for field in ('hand_velocities', 'socket_forces'):
        assert list(getattr(a, field)) == list(getattr(b, field)), field
    assert list(b.planted_slots) == (list(a.planted_slots) if remaining is None else remaining)


def redirect_jump(s, row, delta, key):
    serial = body.get_editor_property('GaitCommandSerial')
    goal = u.BeholderMotionGoal()
    goal.center, goal.seconds = origin+u.Vector(*delta), 2.
    goal.jump, goal.orientation = case != 'jumpwish', body.get_actor_rotation()
    accepted = api.request_gait_motion(body, [goal])
    after = api.gait_motion(body)
    handover(s, after)
    assert list(s.support_forces) == list(after.support_forces)
    assert body.get_editor_property('GaitCommandSerial') == serial+int(accepted)
    report[key] = row
    if accepted:
        report['target'] = (goal.center-origin).to_tuple()
        report['requestedRotation'] = goal.orientation.to_tuple()
    return accepted


def forecasts(w, enabled):
    u.SystemLibrary.execute_console_command(w, 'beholder.TestNoForecast '+str(int(not enabled)))


def tile_heading(w, s, row):
    """Отключение на взмахе и возврат поля во время торможения CatchBank."""
    x = row[2][0]
    elapsed = s.elapsed
    test = report['case']

    def switch(key, off):
        assert s.suppressed != off and api.suppress_telekinesis(body, off)
        after = api.gait_motion(body)
        handover(s, after)
        assert after.suppressed == off
        report[key] = row

    if x > 3990. and 'enabled' not in report:
        switch('enabled', False)
    disturbed = body.actor_has_tag('StandDisturbed')
    if disturbed and x >= 4483.:
        report.setdefault('tile', row)
        report.setdefault('heading', []).append([row, body.get_actor_rotation().yaw,
            s.angular_velocity.to_tuple(), [m.get_world_location().to_tuple() for m in mounts[::2]]])
    if disturbed and row[7] == [2] and 'off' not in report and x >= (4488.1 if test == 'trailyaw' else 4487.1):
        assert row[8] == [0, 4, 6] and row[6] > 0.
        switch('off', True)
    if 'off' in report and 'back' not in report and elapsed-report['off'][1] >= .19:
        switch('back', False)
    elif test in ('trailreset', 'trailsecond') and 'back' in report and 'reset' not in report and elapsed-report['back'][1] >= .3:
        switch('reset', True)
    fine = 4484. < x < 4490. and disturbed and (row[7] == [2] or (
        'off' in report and elapsed-report['off'][1] < 3.))
    scale = .2 if fine else 1.
    if 'tile' in report and 'off' not in report and x < 4490. and row[7] != [0]:
        scale = .21
    u.GameplayStatics.set_global_time_dilation(w, scale)


def moving_tile(w, s, row):
    """Потеря нагруженной тройки в совместном шаге без поля."""
    assert s.suppressed and not s.field_spent
    x = row[2][0]
    if row[-1] < 7:
        return
    active = body.actor_has_tag('StandDisturbed')
    serial = body.get_editor_property('GaitCommandSerial')
    work = [s.compression_cm, s.stored_joules, s.returned_joules, s.dissipated_joules]
    report.setdefault('bank', []).append([row, active, serial, work, s.angular_velocity.to_tuple(),
        s.linear_impulse.to_tuple(), s.angular_impulse.to_tuple()])
    forced = report['case'] == 'trailfree'
    if not active:
        assert row[-1] == 7 and 'loaded' not in report
        if x < 4430.:
            return
        u.GameplayStatics.set_global_time_dilation(w, .05)
        if x <= 4480.5 or len(row[8]) != 4:
            return
        lost = [k for k, tips in previous.items() if any(
            4300. < t.x < 4420. and t.y < 0. and t.z < -100. for t in (v-origin for v in tips))]
        if not lost:
            return
        k, = lost
        assert len(previous[k]) == 3 and s.support_forces[k].length() > 0.
        assert s.velocity.x > .01
        report.update(loaded=row, brokenSlot=k, upperTips=[(v-origin).to_tuple() for v in previous[k]])
        if forced:
            forecasts(w, False)
        return
    k = report['brokenSlot']
    if 'caught' not in report and k not in row[8]:
        assert not s.support_forces[k].length() and k not in previous
        assert not forced or row[9] == 'Physics'
        report.setdefault('lost', row)
    elif 'caught' not in report:
        assert 'lost' in report and len(row[8]) == 4
        report['caught'] = row
        if forced:
            forecasts(w, True)
    if 'caught' in report and 'lowerTips' not in report and k in previous:
        report['lowerTips'] = [(v-origin).to_tuple() for v in previous[k]]
        u.GameplayStatics.set_global_time_dilation(w, 1.)
    if row[-1] == 8:
        assert 'lowerTips' in report


def trail_frame(w, s, row):
    """Короткие остатки кадра на ступенях и после ворот; отключение поля после провала плитки."""
    test = report['case']
    now, elapsed, (x, y, z) = row[:3]
    assert now < 1150. and not report['repeats'] and not body.actor_has_tag('StandComplete'), row
    # После спуска четвёртое желание выполнено, пока открываются ворота.
    # В это время Reached относится к желанию, а не ко всей трассе T.
    if s.reached:
        assert s.selected_goal == 3 and math.dist(row[2], (2840., 0., 0.)) < .1, row
        assert not row[7] and row[8] == [0, 2, 4, 6] and s.velocity.length() < .001, row
        assert now-report.setdefault('gateAt', now) < 2., row
    report.setdefault('ranges', {}).setdefault(str(s.selected_goal), row)
    if 2290. < x < 2385. or 4210. < x < 4280. or 4510. < x < 4565.:
        report.setdefault('cuts', []).append([row, s.angular_velocity.to_tuple(),
            [f.to_tuple() for f in s.socket_forces], list(s.leg_limits), [v.to_tuple() for v in s.hand_velocities]])
    tilt = test in ('trailloss', 'traillean', 'trailhand')
    # Контроль отказа поля требует, чтобы оно действительно несло часть
    # веса. На совместном шаге FootDrive работает одними лапами даже
    # после включения K. До ворот выбираем обычное окно рельефа (Ctrl+2).
    if tilt or test in ('trailsecond', 'trailslow', 'trailpace', 'trailauto'):
        start, end = (2500., 2750.) if tilt or yaw_cut else (1600., 1990.) if test == 'trailslow' else (3960., 4120.)
        if 'pace' not in report and start < x < end:
            press(w, 'LeftControl')
            press(w, 'Zero' if test == 'trailauto' else 'Two')
            report['pace'] = row
    if yaw_cut:
        tile_heading(w, s, row)
    if stride_loss:
        moving_tile(w, s, row)
    if trail_exit:
        # При 3 Гц пересечение кромки может уместиться между кадрами.
        # В двух дополнительных опытах варьируем только шаг мира копии.
        if test == 'trailplain':
            assert u.GameplayStatics.get_global_time_dilation(w) == 1.
        else:
            i = report['frames']
            scale = 1.0000002 if test == 'trailclock' else .71+.24*math.cos(1.71*i)
            u.GameplayStatics.set_global_time_dilation(w, scale)
        if row[-1] >= 7:
            report.setdefault('exit', []).append([row, body.actor_has_tag('StandDisturbed'),
                [v.to_tuple() for v in s.support_forces], [(m.get_world_location()-origin).to_tuple() for m in mounts],
                {k: [(v-origin).to_tuple() for v in tips] for k, tips in previous.items()}])
    if tilt and x > 4528.43 and 'enabled' not in report:
        assert s.suppressed and body.actor_has_tag('StandDisturbed')
        report['enabled'] = row
        toggle(w)
    threshold = -.01155 if test == 'traillean' else -.01095
    if (tilt and 'enabled' in report and 'cut' not in report and not s.suppressed and 4545. < x < 4555. and
            row[7] == [2] and max(s.angular_velocity.x, s.angular_velocity.y) < threshold):
        assert s.velocity.length() < .001 and row[8] == [0, 4, 6] and s.field_spent > 0., row
        report['cut'] = [row, s.angular_velocity.to_tuple()]
        if test == 'trailhand':
            pose = (body.get_actor_location(), body.get_actor_rotation(),
                    [(m.get_world_location(), m.get_world_rotation()) for m in mounts])
            assert api.suppress_telekinesis(body, True)
            after = api.gait_motion(body)
            handover(s, after)
            assert after.suppressed and not after.field_spent and not after.reached
            assert list(s.support_forces) == list(after.support_forces) and s.stored_joules == after.stored_joules
            assert pose == (body.get_actor_location(), body.get_actor_rotation(),
                            [(m.get_world_location(), m.get_world_rotation()) for m in mounts])
            report['handover'] = True
        else:
            toggle(w)
    if 'cut' in report and now > report['cut'][0][0]:
        assert s.suppressed and not s.field_spent, row
        assert report.setdefault('afterImpulse', s.field_impulse.to_tuple()) == s.field_impulse.to_tuple()
        if row[8] == [0, 2, 4, 6]:
            report.setdefault('caught', row)
    if s.selected_goal >= 8:
        assert s.selected_goal == 8 and abs(x-4600.) < .1 and len(report['ranges']) == 9, row
        assert not row[7] and row[8] == [0, 2, 4, 6] and s.velocity.length() < .001
        assert s.angular_velocity.length() < .0001 and body.actor_has_tag('StandDisturbed')
        assert not tilt or 'caught' in report
        if yaw_cut:
            assert 'back' in report and (test not in ('trailreset', 'trailsecond') or 'reset' in report)
            assert abs(body.get_actor_rotation().yaw) < .01146
        assert test not in ('trailslow', 'trailpace', 'trailauto') or 'pace' in report
        report['finish'] = row
        return True
    scale = 1.
    if yaw_cut or stride_loss or trail_exit:
        return False
    if tilt and 4545. < x < 4560.:
        scale = .056 if row[7] == [2] else .26
    elif not tilt and test != 'trailauto' and (2300. < x < 2360. or
            (4218. < x < 4261. and test != 'trailctrl') or 4545. < x < 4560.):
        i = report['frames']-1
        scale = 1.3 if i % 83 == 0 else .14+.078*math.sin(2.41*i)+.048*math.cos(.171*i)
    u.GameplayStatics.set_global_time_dilation(w, scale)
    return False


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


def landing_face(w, wall):
    # Только простая коллизия в собственном PIE, без установки в уровень.
    axis = u.Vector(1, 0, 0) if wall else up
    surface = block(w, origin, axis)
    surface.set_actor_scale3d(u.Vector(.2, 5., 4.) if wall else u.Vector(5., 5., .2))
    pos = origin+axis*(182. if wall else 190.)+(up*132. if wall else zero)
    surface.set_actor_location_and_rotation(pos, u.Rotator(), False, True)
    tags = ['BeholderPierce=3']
    if case == 'jumpweak':
        surface.set_editor_property('tags', ['BeholderKnown'])
        tags.append('BeholderStrengthN=75')
    surface.static_mesh_component.set_editor_property('component_tags', tags)
    report['block'] = [pos.to_tuple(), surface.get_actor_scale3d().to_tuple(), tags]
    return surface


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
        body_force += f+s.seat_forces[i]+s.tether_forces[i]+s.suspension_forces[i]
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
    if str(s.method) in ('Walk', 'FastWalk', 'Trot', 'Run', 'Gallop') and case in (
            'road', 'steps', 'bare', 'course', 'rate', 'walk'):
        # Проверять и те кадры, которые не попали в разреженный журнал.
        # На стыке с лазанием метод уже может называться Walk, хотя
        # неподвижная четвёрка осталась от предыдущей поверхности.
        roles = report.setdefault('quartet', dict(stance=0, swing=0, transition=0, moving=0,
                                                   reserveReaction=0., minHeld=4))
        free, held = list(api.swing_slots(body)), list(s.planted_slots)
        active = s.velocity.length() > .001 or s.angular_velocity.length() > .0001 or bool(free)
        if not active and sorted(held) != [0, 2, 4, 6]:
            assert len(set(held)) == len(held) == 4, (s.elapsed, held)
            roles['transition'] += 1
        else:
            limit = dict(Walk=1, FastWalk=2, Trot=2, Run=3, Gallop=4)[str(s.method)]
            assert len(free) <= limit and sorted(free+held) == [0, 2, 4, 6], (s.elapsed, free, held)
            roles['swing' if free else 'stance'] += 1
            roles['moving'] += int(active)
            roles['minHeld'] = min(roles['minHeld'], len(held))
            reserve = max(s.support_forces[i].length() for i in (1, 3, 5, 7))
            roles['reserveReaction'] = max(roles['reserveReaction'], reserve)
            assert not reserve and not any(i % 2 for i in slots), (s.elapsed, reserve, slots)


def check_moment(s, held, row):
    # У свободного навершия дополнительная пара переносит точку приложения
    # из гнезда в кисть. У опорного усилие действует в гнезде.
    center = body.get_editor_property('Shell').get_world_location()
    moment = s.field_torque+s.contact_torque
    spans = []
    for i in range(8):
        at = mounts[i].get_world_location()
        if i in held:
            socket = roots[i].get_world_location()
            spans.append((at-socket).length())
            at = socket
        moment += (at-center).cross(s.socket_forces[i]+s.seat_forces[i]+s.tether_forces[i]+s.suspension_forces[i])*.01
    error = (moment-api.drive_moment(body)*56.84).length()
    assert error < .01, (row, moment, error)
    return error, spans


def swing_frame(w, s, row):
    """Отличать перенос на двух захватах от случайного провала числа контактов."""
    point, velocity = row[2:4]
    swing, held = row[7:9]
    assert s.coupled_hands and not report['repeats'] and (velocity[0] >= -.001 or 'redirect' in report), row
    arcs = report.setdefault('arcs', [])
    if not swing:
        assert set(held) == {1, 3, 5, 7}
        if arcs and 'caught' not in arcs[-1]:
            a = arcs[-1]
            a['caught'] = row
            a['landed'] = {i: (mounts[i].get_world_location()-origin).to_tuple() for i in a['moving']}
            assert all(s.hand_velocities[i].length() < .001 and s.support_forces[i].length() < .001
                       for i in a['moving']), row
            assert a['minZ'] < -10. and a['down'] and a['up'] and a['peak'] > velocity[0]+5.
            assert a['first'][2][0]+25. < point[0] and velocity[0] > 1.
        report['relay'] = row
        report['loads'] = [v.length() for v in s.support_forces]
        if report['case'] == 'vinerelay' and arcs and 'redirect' not in report:
            turn(s, row)
        if report['case'] == 'vinewishrelay' and arcs and 'refusedStep' not in report:
            refuse_turn(s, row)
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
    error, spans = check_moment(s, held, row)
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
    if report['case'] in ('vinewish', 'vinewishup') and 'refusedStep' not in report and point[2] < -12.:
        if report['case'] != 'vinewishup' or velocity[2] > 2.:
            refuse_turn(s, row)
    if redirecting and report['case'] != 'vinerelay' and 'redirect' not in report and point[2] < -12.:
        if report['case'] != 'vineup' or velocity[2] > 2.:
            turn(s, row)
    if report['case'] == 'vineview':
        n = len(report['images'])
        if n < 8 and len(arcs) == 2+n//4:
            if (point[2] > -4. and velocity[2] < 0., point[2] < -10.,
                velocity[2] > 1., point[2] > -4. and velocity[2] > 0.)[n % 4]:
                capture(w, row)


def refuse_turn(s, row):
    step = u.BeholderMotionGoal()
    step.center, step.seconds = body.get_actor_location()+u.Vector(0., 120., 0.), 1.
    serial = body.get_editor_property('GaitCommandSerial')
    assert not api.request_gait_motion(body, [step])
    unchanged = api.gait_motion(body)
    handover(s, unchanged)
    assert s.selected_goal == unchanged.selected_goal and s.method == unchanged.method
    assert list(s.support_forces) == list(unchanged.support_forces)
    assert serial == body.get_editor_property('GaitCommandSerial')
    report['refusedStep'] = row


def turn(s, row):
    step = u.BeholderMotionGoal()
    test = report['case']
    step.center = origin+u.Vector(row[2][0]+45. if test == 'vineredirect' else 311.,
                                 5. if test == 'vineredirect' else 12., 0.)
    step.seconds = 6. if test == 'vineredirect' else 2.
    if test == 'vineturn':
        step.orientation = u.Rotator(yaw=10.)
    assert api.request_gait_motion(body, [step]), row
    changed = api.gait_motion(body)
    handover(s, changed)
    assert changed.selected_goal == 0 and not changed.reached
    report['redirect'], report['target'] = row, (step.center-origin).to_tuple()
    report['scheduled'] = changed.scheduled_seconds


def lids():
    return [body.get_editor_property('Driver'+str(i)).get_editor_property('ChildActor')
            .get_editor_property('Leg7ZLidCurrent').to_tuple() for i in range(8)]


def last_hook(s, row):
    """Убрать разгруженные панели, повернуть на оставшихся захватах и отпустить их."""
    now, elapsed, point, velocity, _, _, field, moving, held, method, _ = row
    anchors = [1, 5] if report['case'] in ('vinepair', 'vinecatchtwo', 'vinecatchcut') else [5]
    assert s.suppressed == ((report['case'] == 'vinecatchcut' and 'exit' in report) or
                            ('weak' in report and 'returned' not in report))
    assert not report['repeats'] and now < 95., row
    if 'unloading' not in report:
        if held != [1, 3, 5, 7] or moving or point[0] < 239.99 or s.velocity.length() > .001:
            return False
        goal = u.BeholderMotionGoal()
        goal.center, goal.seconds = origin+u.Vector(340., 0., -12.), 4.
        assert api.request_gait_motion(body, [goal]), row
        before = api.gait_motion(body)
        handover(s, before)
        assert str(before.method) == 'Levitate'
        report['unloading'] = row
    elif 'one' not in report:
        assert held == [1, 3, 5, 7] and method == 'Levitate', row
        if max(f.length() for f in s.support_forces) > 1.e-7:
            return False
        for panel in planes[len(anchors)-1:]:
            panel.set_actor_enable_collision(False)
        goal = u.BeholderMotionGoal()
        goal.center, goal.seconds = origin+u.Vector(252., 8., -8.), 3.
        goal.stealth, goal.orientation = True, u.Rotator(yaw=12.)
        assert api.request_gait_motion(body, [goal]), row
        after = api.gait_motion(body)
        handover(s, after, anchors)
        assert str(after.method) == 'AnchorTurn', after.method
        report['one'] = row
        report['anchors'] = {i: mounts[i].get_world_location().to_tuple() for i in anchors}
        report['peaks'] = {i: 0. for i in anchors}
    elif 'weak' in report:
        assert elapsed > report['weak'][1] and now-report['weak'][0] < 12., row
        assert 5 in held and method != 'CatchStride'
        if 'returned' not in report:
            assert not field and not s.reached and s.system_velocity.z < -.1, row
            report['fall'] = row
            assert api.suppress_telekinesis(body, False)
            handover(s, api.gait_motion(body))
            report['returned'] = row
            return False
        if 'braking' not in report:
            assert field > 0. and s.system_velocity.z > report['fall'][4][2], row
            report['braking'] = row
        if s.reached:
            assert s.velocity.length() < .001 and s.angular_velocity.length() < .0001
            assert all(v.length() < .001 for v in s.hand_velocities)
            if elapsed-report.setdefault('rest', row)[1] >= .5:
                report['held'] = row
                return True
        return False
    elif 'catchRequest' in report:
        assert set(anchors).issubset(held) and now-report['catchRequest'][0] < 14., row
        for i in anchors:
            assert math.dist(report['anchors'][i], mounts[i].get_world_location().to_tuple()) < .001
        if 'exit' not in report:
            assert method == 'CatchStride'
            # Проверяется сила последнего полушага. Новая опора появилась
            # только в его конце: до касания кисть тормозила в воздухе.
            supports = anchors if 'caught' not in report else held
            error, _ = check_moment(s, supports, row)
            report['momentError'] = max(report.get('momentError', 0.), error)
            if moving:
                assert held == anchors and len(moving) == 3-len(anchors)
                assert all(len(previous[i]) == 3 for i in anchors)
                if 'air' not in report:
                    report['air'], report['takeoffLids'] = row, lids()
                    assert all(min(report['lookout'][i]) > 0. and max(report['takeoffLids'][i]) < .001
                               for i in moving)
            if len(held) >= 3:
                if 'caught' not in report:
                    assert 'air' in report and not moving and s.velocity.length() > 1., row
                    report['caught'] = row
                    report['atContact'] = [[i, s.support_forces[i].length(), s.hand_velocities[i].length()]
                                           for i in report['air'][7]]
                    for i in set(held)-set(anchors):
                        assert s.support_forces[i].length() < .001 and s.hand_velocities[i].length() < .001
                if s.reached:
                    assert math.dist(point, report['target']) < .001 and len(held) == 3
                    assert all(s.support_forces[i].length() > 1. for i in held)
                    assert s.velocity.length() < .001 and s.angular_velocity.length() < .0001
                    report['exit'] = row
                    report['loadsAtExit'] = [f.to_tuple() for f in s.support_forces]
                    report['fieldAtExit'] = s.field_force.to_tuple()
                    if report['case'] == 'vinecatchcut':
                        assert api.suppress_telekinesis(body, True)
                        handover(s, api.gait_motion(body))
            return False
        if report['case'] == 'vinecatchcut':
            assert s.suppressed and not field and len(held) >= 3
            if not s.reached:
                report.setdefault('recover', row)
                return False
            assert 'recover' in report
        elif math.dist(point, report['target']) > .001 or not s.reached:
            raise AssertionError(row)
        assert s.velocity.length() < .001 and s.angular_velocity.length() < .0001
        assert all(v.length() < .001 for v in s.hand_velocities)
        rest = report.setdefault('rest', row)
        if min(elapsed-rest[1], now-rest[0]) >= .5:
            report['held'] = row
            return True
    elif 'leave' not in report:
        assert method == 'AnchorTurn' and held == anchors and field > 0., row
        for i in anchors:
            assert math.dist(report['anchors'][i], mounts[i].get_world_location().to_tuple()) < .001
            load = s.support_forces[i].length()
            if load > 1.:
                assert len(previous[i]) == 3 and s.hand_velocities[i].length() < .001
                report['peaks'][i] = max(report['peaks'][i], load)
        if not reach_from_hook and 'refusedStep' not in report and elapsed-report['one'][1] > 1. and s.velocity.length() > 1.:
            assert all(s.support_forces[i].length() > 1. for i in anchors)
            refuse_turn(s, row)
        if s.reached:
            report['turnYaw'] = body.get_actor_rotation().yaw
            assert abs(report['turnYaw']-12.) < .01 and min(report['peaks'].values()) > 100.
            assert (reach_from_hook or 'refusedStep' in report) and s.angular_velocity.length() < .0001
            assert math.dist(point, (252., 8., -8.)) < .01 and s.velocity.length() < .001
            goal = u.BeholderMotionGoal()
            if reach_from_hook:
                goal.center, goal.seconds = origin+u.Vector(332., 8., -8.), 4.
                goal.stealth, goal.orientation = True, body.get_actor_rotation()
                report['lookout'] = lids()
                if report['case'] == 'vinecatchblock':
                    # Нет доступного нового ряда; прийти туда нельзя и в полёте.
                    stop = block(body.get_world(), goal.center, up)
                    stop.set_actor_location(goal.center, False, True)
                    assert not api.request_gait_motion(body, [goal])
                    handover(s, api.gait_motion(body))
                    assert report['lookout'] == lids()
                    report['blocked'] = row
                    return True
                planes[1].set_actor_enable_collision(True)
                if report['case'] == 'vinecatchweak':
                    assert api.suppress_telekinesis(body, True)
                    falling = api.gait_motion(body)
                    handover(s, falling)
                    assert falling.suppressed and not falling.field_spent
                    assert not api.request_gait_motion(body, [goal])
                    handover(falling, api.gait_motion(body))
                    report['weak'] = row
                    return False
                assert api.request_gait_motion(body, [goal]), row
                changed = api.gait_motion(body)
                handover(s, changed)
                assert report['lookout'] == lids()
                assert str(changed.method) == 'CatchStride', changed.method
                report['catchRequest'], report['target'] = row, (goal.center-origin).to_tuple()
                return False
            goal.center, goal.seconds = origin+u.Vector(342., 8., -8.), 3.
            assert api.request_gait_motion(body, [goal])
            handover(s, api.gait_motion(body))
            report['leave'] = row
    else:
        assert method == 'Levitate' and held in (anchors, []), row
        if held:
            report['unloaded'] = max(s.support_forces[i].length() for i in anchors)
        else:
            assert report['unloaded'] < 1.e-6
        if s.reached:
            assert not held and math.dist(point, (342., 8., -8.)) < .01
            assert s.velocity.length() < .001 and s.angular_velocity.length() < .0001
            assert all(v.length() < .001 for v in s.hand_velocities)
            report.setdefault('stopped', row)
            if elapsed-report['stopped'][1] >= .5:
                report['held'] = row
                return True
    return False


def lost_landing(w, s, row):
    global phase, mark
    first = report['drop']
    dt = row[1]-first[1]
    assert s.suppressed and not s.field_spent and not s.reached and not row[8] and not previous, row
    assert not body.actor_has_tag('StandComplete') and not body.actor_has_tag('BoundSeries')
    assert dt > 0. and row[0]-first[0] < 4., (row, first)
    assert math.dist(row[4], [first[4][0], first[4][1], first[4][2]-980.*dt]) < .01, (row, first)
    if dt >= .36:
        assert str(s.method) != 'Bound' and row[2][0] > first[2][0]+100.
        report.update(rest=row, tags=[str(t) for t in body.tags])
        phase, mark = 'return_arena', row[0]
        press(w, 'BackSpace')
    return False


def motion_sample(s, row, playback):
    p = row[2]
    feet = [(m.get_world_location()-origin).to_tuple() for m in mounts]
    forces = [f.length() for f in s.support_forces]
    axis = body.get_actor_up_vector()
    here = dict(row=row, playback=playback, center=(s.system_center-origin).to_tuple(), feet=feet, forces=forces,
                hand_vz=[v.z for v in s.hand_velocities],
                orientation=body.get_actor_rotation().to_tuple(), rotation_rate=s.angular_velocity.to_tuple(),
                reactions=[f.to_tuple() for f in s.support_forces],
                spans=[(mounts[i].get_world_location()-roots[i].get_world_location()).to_tuple() for i in (0, 2, 4, 6)],
                hand_dx=[feet[i][0]-(roots[i].get_world_location()-origin).x for i in (0, 2, 4, 6)],
                supportX=[f.x for f in s.support_forces],
                turn=math.atan2(axis.x, axis.z), omega=s.angular_velocity.y,
                spring=[f.length() for f in s.suspension_forces], stroke=s.compression_cm,
                stored=s.stored_joules, stroke_peak=s.stroke_peak_joules,
                returned=s.returned_joules, lost=s.dissipated_joules,
                caught=list(s.tension_impulses), drive=[f.to_tuple() for f in s.socket_forces])
    # Момент импульса всех девяти масс относительно общего центра.
    def spin(mass, at, velocity):
        x, y, z = [a-b for a, b in zip(at, here['center'])]
        dx, dy, dz = [a-b for a, b in zip(velocity, row[4])]
        return [d*mass*.0001 for d in (y*dz-z*dy, z*dx-x*dz, x*dy-y*dx)]
    parts = [spin(500., p, row[3])] + [spin(10., h, v.to_tuple()) for h, v in zip(feet, s.hand_velocities)]
    here['moment'] = [50.*w+sum(m) for w, m in zip(here['rotation_rate'], zip(*parts))]
    here['angular'] = here['moment'][1]
    if linked or striding or case == 'road':
        here.update(hands=[v.to_tuple() for v in s.hand_velocities],
                    impulse=s.linear_impulse.to_tuple(), spin_impulse=s.angular_impulse.to_tuple())
    return here


def stride_contacts(here, s, row):
    slots, points, _, loads = api.claw_contacts(body)
    torque = u.Vector()
    for point, load in zip(points, loads):
        arm = (point-s.system_center)*.01
        torque += arm.cross(load*5684.)
    here.update(torque=torque.to_tuple(), tips=list(slots),
                peak_tip=max((f.length()*5684. for f in loads), default=0.))
    assert sorted(slots) == sorted(list(row[8])*3), (slots, row)
    for k in row[8]:
        total = sum((f*5684. for slot, f in zip(slots, loads) if slot == k), u.Vector())
        assert (total-s.support_forces[k]).length() < .0001, (row, k, total)
    return slots, points, loads


def bound_frame(w, s, row):
    global phase, mark
    assert s.suppressed and not s.field_spent and not s.contact_force.length()
    assert row[0]-report.setdefault('readyAt', row[0]) < 60., row
    playback = u.GameplayStatics.get_global_time_dilation(w)
    if not case.endswith('normal'):
        assert abs(playback-1.) < 1.e-6, (row, playback)
    assert report.setdefault('fieldImpulse', s.field_impulse.to_tuple()) == s.field_impulse.to_tuple()
    assert not body.actor_has_tag('StandFailed')
    if body.actor_has_tag('BoundRefused'):
        assert refusal and not report.get('bounds') and not body.actor_has_tag('StandComplete')
        assert body.get_editor_property('StanceValid') and sorted(row[8]) == [0, 2, 4, 6]
        assert math.dist(row[2], zero.to_tuple()) < .001 and s.velocity.length() < .001
        if row[0]-report.setdefault('arrival', row)[0] >= .65:
            report.update(rest=row, tags=[str(t) for t in body.tags], flights=[])
            phase, mark = 'return_arena', row[0]
            press(w, 'BackSpace')
        return False
    if striding:
        assert row[9] in ('Walk', 'FastWalk', 'Trot', 'Run', 'Gallop'), row
        assert not body.actor_has_tag('BeholderJumpStand')
    elif linked:
        assert row[9] in ('Walk', 'Bound')
        assert not body.actor_has_tag('BeholderJumpStand')
    elif str(s.method) != 'Bound':
        assert row[0]-report['readyAt'] < 3. and 'bounds' not in report, (row, list(body.tags))
        return False
    assert s.selected_goal == 0
    assert body.actor_has_tag('BoundRefused') == refusal, (case, row, list(body.tags))
    p = row[2]
    here = motion_sample(s, row, playback)
    feet, forces = here['feet'], here['forces']
    incoming = linked and row[9] == 'Walk' and 'bounds' not in report
    path = report.setdefault('link' if incoming else 'bounds', [])
    axis = body.get_actor_up_vector()
    assert min(here['stored'], here['stroke_peak'], here['lost'], here['returned'], here['stroke']) >= -.00001
    if not row[8]:
        assert here['stroke_peak'] == 0.
    assert axis.z > 0. and not any(forces[1::2]) and not any(here['spring'][1::2])
    assert set(row[8]) <= {0, 2, 4, 6} and len(row[8]) == len(set(row[8])), row
    assert sorted(row[7]) == sorted({0, 2, 4, 6}-set(row[8])), row
    assert not any(forces[i] for i in row[7])
    assert all((mounts[i].get_world_location()-roots[i].get_world_location()).length() < .001
               for i in (1, 3, 5, 7))
    if incoming:
        assert not s.reached and len(row[7]) <= 1 and row[0]-report['readyAt'] < 18.
        path.append(here)
        return False
    prior = path[-1] if path else None
    # Проверять и подготовку, и торможение. Стабильная конечная поза
    # сама по себе не исключает перелёта с последующим откатом.
    assert min(row[3][0], row[4][0]) >= -.001 and p[0] >= -.001, row
    if prior:
        assert p[0]+.001 >= prior['row'][2][0] and here['center'][0]+.001 >= prior['center'][0], row
        assert all(here[k]+1.e-6 >= prior[k] for k in ('returned', 'lost')), (row, here['returned'], here['lost'])
        if row[8] and not striding:
            assert here['stroke_peak']+1.e-6 >= prior['stroke_peak']
    path.append(here)
    if case.endswith('normal'):
        if len(path) in (2, 6):
            press(w, 'O')
        if len(path) == 4:
            assert 0. < playback < 1.
        if len(path) <= 2 or len(path) > 8:
            assert abs(playback-1.) < 1.e-6, (row, playback)
    flights = report.setdefault('flights', [])
    if striding:
        assert not any(here['caught']) and not report['repeats']
        assert not body.actor_has_tag('BoundInterrupted')
        slots, points, loads = stride_contacts(here, s, row)
        if case in ('boundchange', 'boundstop') and 'redirect' not in report and p[0] >= 450.:
            walking = case == 'boundstop'
            center = origin+u.Vector(3000. if walking else 3300., 0., 0.)
            stamp = time.monotonic()
            state = api.preview_stride_brake(body, center)
            report.setdefault('preview', []).append([p[0], state, time.monotonic()-stamp])
            assert state >= 0 and p[0] < 2200., (state, row)
            if (state and p[0] >= 1300. and len(row[8]) == (2 if walking else 0) and
                    (not walking or here['stored'] > 1.)):
                assert min(row[3][0], row[4][0]) > 100.
                target, = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.TargetPoint)
                           if (a.get_actor_location()-origin-u.Vector(5000., 0., 0.)).length() < .01]
                assert 'UEDPIE_' in target.get_path_name()
                serial = body.get_editor_property('GaitCommandSerial')
                goal = u.BeholderMotionGoal()
                goal.center = center
                goal.cruise_speed, goal.walk_only = (200. if walking else 240.), walking
                goal.seconds = (goal.center.x-origin.x-p[0])/goal.cruise_speed
                before = time.monotonic()
                accepted = api.request_gait_motion(body, [goal])
                delay = time.monotonic()-before
                after = api.gait_motion(body)
                handover(s, after)
                for key in ('support_forces', 'suspension_forces', 'tension_impulses'):
                    assert list(getattr(s, key)) == list(getattr(after, key)), key
                for key in ('compression_cm', 'stored_joules', 'returned_joules', 'dissipated_joules',
                            'stroke_peak_joules', 'system_center', 'system_velocity', 'method'):
                    assert getattr(s, key) == getattr(after, key), key
                slots2, points2, _, loads2 = api.claw_contacts(body)
                assert list(slots2) == list(slots) and list(points2) == list(points)
                assert all((a-b).length() < 1.e-7 for a, b in zip(loads, loads2))
                assert [(m.get_world_location()-origin).to_tuple() for m in mounts] == feet
                assert list(api.swing_slots(body)) == row[7] and accepted, row
                assert body.get_editor_property('GaitCommandSerial') == serial+1
                assert target.set_actor_location(goal.center, False, True)
                report.update(goalCm=goal.center.x-origin.x, redirect=dict(frame=len(path)-1, seconds=delay,
                              contacts=len(slots), stored=here['stored'], speed=row[4][0]))
        if case.endswith('normal'):
            pc = u.GameplayStatics.get_player_controller(w, 0)
            if len(path) == 10:
                report['tracking'] = pc.get_view_target().get_path_name()
                press(w, 'C')
            if len(path) == 14:
                report['free'] = pc.get_view_target().get_path_name()
                assert report['free'] != report['tracking']
                press(w, 'C')
            if len(path) == 18:
                assert pc.get_view_target().get_path_name() == report['tracking']
        if case.endswith('view'):
            held = len(row[8])
            key = ('finish' if s.reached else 'brake' if p[0] > 4700. and held == 3 else
                   'flight' if not held and p[0] > 2000. else 'one' if held == 1 and p[0] > 1400. else
                   'double' if held == 2 and p[0] > 2400. and row[8] == [0, 6] else
                   'diagonal' if held == 2 and p[0] > 1800. and row[8] == [2, 4] else
                   'trot' if held == 2 and row[9] == 'Trot' else
                   'step' if held == 3 and p[0] > 15. else 'stance' if len(path) == 1 else '')
            if key and key not in report.setdefault('seen', []):
                report['seen'].append(key)
                capture(w, row)
        if bound_test == 50:
            assert len(row[8]) >= 2 and row[9] in ('Walk', 'FastWalk'), row
        if not row[8]:
            assert not any(forces) and not here['stored']
            if prior and prior['row'][8]:
                flights.append(len(path)-1)
        if not s.reached:
            return False
        assert (case in ('boundchange', 'boundstop')) == ('redirect' in report)
        assert abs(p[0]-report['goalCm']) < .001 and math.hypot(*p[1:]) < .001
        assert sorted(row[8]) == [0, 2, 4, 6] and body.get_editor_property('StanceValid')
        assert max(s.velocity.length(), s.angular_velocity.length(), here['stored']) < .001
        arrival = report.setdefault('arrival', row)
        if min(row[0]-arrival[0], row[1]-arrival[1]) >= .6:
            assert body.actor_has_tag('StandComplete') and here['returned'] > 0.
            report.update(rest=row, tags=[str(t) for t in body.tags])
            phase, mark = 'return_arena', row[0]
            press(w, 'BackSpace')
        return False
    count = 11 if bound_test == 45 else 3 if series_only else 1
    walking = bound_test == 43 and 'handoff' not in report
    def record_step(key, missed):
        if row[7] and (not prior or prior['row'][7] != row[7]):
            report.setdefault(key, []).append(row[7][0])
        elif prior and not row[7] and not prior['row'][7]:
            # При 3 Гц весь перенос может попасть между двумя кадрами
            # с четвёркой. Его маску и время сверяет review_pounce.
            moved = [k for k in row[8] if math.dist(feet[k], prior['feet'][k]) > .001]
            if moved:
                k, = moved
                assert row[1]-prior['row'][1] >= .59 and feet[k][0] > prior['feet'][k][0]+90.
                report.setdefault(key, []).append(k)
                report.setdefault(missed, []).append(len(path)-1)

    if linked:
        assert report.get('link') and (row[9] == 'Walk') == ('walkOut' in report)
        if 'handoff' not in report:
            walking = True
            assert not flights and len(row[7]) <= 1 and p[0] < 130.01
            record_step('steps', 'betweenFrames')
            if abs(p[0]-130.) < .002 and abs(row[3][0]-25.) < .00001:
                assert not row[7] and row[4][0] > 20.
                report['handoff'] = len(path)-1
        elif 'walkOut' in report:
            walking = True
            assert len(row[7]) <= 1 and len(flights) == 1
            record_step('tailSteps', 'tailBetweenFrames')
        elif flights and abs(p[0]-510.) < .002 and abs(row[3][0]-24.) < .00001 and abs(row[3][2]) < .00001:
            assert not row[7] and row[4][0] > 20.
            report['walkOut'] = len(path)-1
    elif walking:
        assert len(row[8]) in (3, 4) and not flights and p[0] <= 200.001
        record_step('steps', 'betweenFrames')
        if abs(p[0]-200.) < .00001:
            assert not row[7] and len(report['steps']) == 8 and set(report['steps']) == {0, 2, 4, 6}
            assert row[3][0] > 20. and row[4][0] > 20.
            report['handoff'] = len(path)-1
    # Проекция на направление конкретного прыжка, независимо от разворота.
    def along(r, j):
        angle = math.radians(j*8. if bound_test == 30 else 0.)
        return [h[0]*math.cos(angle)+h[1]*math.sin(angle) for h in r['spans']]
    if not walking and prior and len(prior['row'][8]) == 4 and len(row[8]) < 4:
        if flights and flights[-1]['rear_on'] == len(path)-2:
            # Вся четвёрка и остаток толчка уместились между публикациями.
            # Последнюю разгрузку и её время сверяет журнал Bound release.
            assert sorted(row[8]) == [0, 2] and row[3][2] > 0. and prior['row'][3][2] < 0.
            report.setdefault('betweenReleases', []).append(len(flights))
        else:
            assert max(along(prior, len(flights))) < 0. and prior['row'][3][2] > 0., prior
            assert max(prior['forces'][i] for i in row[7]) < .001
        report.setdefault('front_off', []).append(len(path)-2)
    if not walking and prior and len(prior['row'][8]) < 4 and len(row[8]) == 4:
        assert min(along(here, len(flights)-1)) > 0. and row[3][2] < 0., here
        assert max(forces[i] for i in prior['row'][7]) < .001
        flight = flights[-1]
        front_off = report['front_off'][-1]
        flight.update(front_off=front_off, rear_on=len(path)-1)
        # Минимум скорости на промежуточной опоре будет известен
        # после следующего отрыва. Здесь проверяем порядок событий.
        assert front_off < flight['lift'] < flight['touch'] < flight['rear_on']
        assert path[front_off]['row'][1] < path[flight['lift']]['row'][1]
        assert path[flight['touch']]['row'][1] < row[1]
    far = len(flights) == count and report['edges'][1] > report['edges'][0]
    lo, hi = (report['edges'][1], math.inf) if far else (-math.inf, report['edges'][0])
    if 'banks' in report:
        lo, hi, level = report['banks'][len(flights)]
    for i in row[8]:
        assert lo <= feet[i][0] <= hi
    for tips in previous.values():
        assert len(tips) == 3
        assert all(lo <= t.x-origin.x <= hi for t in tips)
        if 'banks' in report:
            assert all(abs(t.z-origin.z-level+report['startHeightCm']) < .01 for t in tips)
    if not row[8]:
        assert prior and not any(forces)
        assert sorted(row[7]) == [0, 2, 4, 6]
        if prior['row'][8]:
            released = set(prior['row'][8])
            assert min(prior['forces'][i] for i in released) > 0., prior
            assert {i for i, impulse in enumerate(here['caught']) if impulse > 0.} == released
            flights.append(dict(lift=len(path)-2, speed=math.hypot(*prior['row'][4][:2])*.01))
        assert not previous
    if flights and 'touch' not in flights[-1]:
        flight = flights[-1]
        start = path[flight['lift']]
        t = row[1]-start['row'][1]
        v = start['row'][4]
        point = [a+b*t for a, b in zip(start['center'], v)]
        point[2] -= 490.*t*t
        assert math.dist(point, here['center']) < .002, (row, point, here['center'])
        assert math.dist(row[4], [v[0], v[1], v[2]-980.*t]) < .002
        assert math.dist(here['moment'], start['moment']) < .005, (row, here['moment'], start['moment'])
        if row[8]:
            assert max(forces) < .001 and all(s.hand_velocities[k].length() < .001 for k in row[8])
            for k in row[8]:
                if any(q['feet'][k][2] > feet[k][2]+5. for q in path[flight['lift']:-1]):
                    continue
                # При 3 Гц единственный кадр в воздухе может прийтись на
                # конец полёта. Для уже свободной кисти нет импульса отрыва.
                # Предел |dF/dt| даёт нижнюю оценку z через 50 мс (см).
                assert k in start['row'][7] and not start['spring'][k] and t > .05
                dt = .05
                az = -980.-100.*start['drive'][k][2]/10.
                jerk = 100.*3500./10.
                dz = start['hand_vz'][k]*dt+az*dt**2/2.-jerk*dt**3/6.
                clearance = start['feet'][k][2]+dz-feet[k][2]
                assert clearance > 5., (k, clearance)
                flight.setdefault('clearanceLowerCm', {})[str(k)] = clearance
            flight.update(touch=len(path)-1, seconds=t, travel=math.dist(p[:2], start['row'][2][:2]),
                          system=math.dist(here['center'][:2], start['center'][:2]))
            assert flight['travel'] > 0. and flight['system'] > 0.
    if case.endswith('view'):
        # Снять совместную работу по направлению внешних реакций.
        # У свободной лапы ненулевое усилие привода не означает опору.
        four = len(row[8]) == 4
        reactions = here['supportX'][::2]
        key = ('finish' if s.reached else 'flight'+str(len(flights)) if not row[8] and row[4][2] < 10.
               else 'resume' if linked and len(path) == 1
               else 'depart' if linked and row[9] == 'Walk' and row[7]
               else 'handoff' if linked and report.get('handoff') == len(path)-1
               else 'release'+str(len(flights)+1) if four and max(forces[4::2]) < .001 and max(here['hand_dx']) < 0.
               else 'receive'+str(len(flights)) if four and flights and flights[-1].get('rear_on') == len(path)-1
               else 'gather' if series_only and four and len(flights) == 1 and min(reactions) > 1.
               else 'stride' if walking and len(report.get('steps', [])) == 7 and len(row[7]) == 1
               else 'brake' if four and len(flights) == count and max(reactions) < -50.
               else 'ready' if not flights and four and row[3][2] > 0. and min(reactions) > 50.
               else 'stance' if len(path) == 1 and len(row[8]) == 4 and abs(p[2]) < .1 else '')
        if key and key not in report.setdefault('seen', []):
            report['seen'].append(key)
            capture(w, row)
    if not s.reached:
        return False
    assert sorted(row[8]) == [0, 2, 4, 6]
    assert sorted(previous) == sorted(row[8])
    assert s.velocity.length() < .001 and s.angular_velocity.length() < .0001
    assert all(v.length() < .001 for v in s.hand_velocities)
    if body.actor_has_tag('StandComplete'):
        assert not (series_only or refusal) and len(flights) == 1 and not body.actor_has_tag('BoundSeries')
        at, land = [path[flights[0][k]] for k in ('lift', 'touch')]
        rear, front = {26: (2, 4), 27: (2, 0), 28: (4, 0), 29: (2, 4)}.get(bound_test, (0, 4))
        assert rear in at['row'][8] and front in land['row'][8], (at['row'], land['row'])
        if not bound_test or bound_test == 31:
            assert sorted(at['row'][8]) == [0, 2] and sorted(land['row'][8]) == [4, 6]
        if bound_test == 31:
            assert max(q['row'][2][2]+report['startHeightCm'] for q in path) > report['ridgeCm']+120.
        assert flights[0]['travel']+.001 >= report['edges'][1]-report['edges'][0]
        assert math.dist(p, [report['goalCm'], 0., 105.-report['startHeightCm']]) < .01 and abs(here['turn']) < .001
    elif body.actor_has_tag('BoundSeries'):
        assert series_only and len(flights) == count
        angles = [math.radians(j*8. if bound_test == 30 else 0.) for j in range(count)]
        goal = [report['goalCm']/count*sum(f(a) for a in angles) for f in (math.cos, math.sin)]
        if run_up:
            assert flights[-1]['travel']+.001 >= report['edges'][1]-report['edges'][0]
            assert max(f['travel'] for f in flights[:-1]) < flights[-1]['travel']
        level = report['banks'][-1][2] if 'banks' in report else 0.
        assert math.dist(p, [*goal, 105.+level-report['startHeightCm']]) < .01 and abs(here['turn']) < .001
        for f, angle in zip(flights, angles):
            vx, vy, _ = path[f['lift']]['row'][4]
            assert abs(math.atan2(vy, vx)-angle) < .0001
        run = path[flights[0]['lift']:flights[-1]['touch']+1]
        assert all(b['row'][1] > a['row'][1] and b['row'][2][0] > a['row'][2][0] for a, b in zip(run, run[1:]))
        assert min(min(f['row'][3][0], f['row'][4][0]) for f in run) > 0.
        for left, right in zip(flights, flights[1:]):
            step = path[left['touch']:right['lift']+1]
            assert right['speed'] > left['speed']+.1
            # Включаем обе двухопорные фазы. Межкадровый минимум
            # сверяется отдельно по интегралу реакций в Bound carry.
            entry = math.hypot(*step[0]['row'][4][:2])
            slowest = min(math.hypot(*f['row'][4][:2]) for f in step)
            assert slowest >= .85*entry, (entry, slowest)
            left.update(min_to_lift=slowest*.01, retained=slowest/entry)
            assert any(len(f['row'][8]) == 4 for f in step)
            # Пик в узлах интегрирования не зависит от попадания кадра
            # внутрь короткого сжатия на четырёх опорах.
            assert step[0]['stroke_peak'] == 0. and step[-1]['stroke_peak'] > 1000.
            left.update(peak_stored=step[-1]['stroke_peak'])
            assert step[-1]['returned'] > step[0]['returned']+1000.
        for flight in flights:
            at, land = [path[flight[k]] for k in ('lift', 'touch')]
            assert sorted(at['row'][8]) == [0, 2] and sorted(land['row'][8]) == [4, 6]
    else:
        return False
    assert body.get_editor_property('StanceValid')
    if 'arrival' not in report:
        target_yaw = {26: 45., 27: 90., 28: 180., 29: 35.}.get(bound_test, 0.)
        assert abs(math.remainder(body.get_actor_rotation().yaw-target_yaw, 360.)) < .001
        assert len(report['front_off']) == len(flights)
        for j, flight in enumerate(flights):
            start = flights[j-1]['rear_on'] if j else report.get('handoff', 0)
            end = flights[j+1]['front_off'] if j+1 < len(flights) else report.get('walkOut', len(path)-1)
            a, b = flight['front_off'], flight['rear_on']
            before, after = (math.hypot(*path[i]['row'][4][:2]) for i in (a, b))
            speed = math.hypot(*path[flight['lift']]['row'][4][:2])
            if j not in report.get('betweenReleases', []):
                assert 0. < speed-before < before
            assert 0. < speed-after < after
            # При редких кадрах можно пропустить минимум и занизить
            # вклад четвёрки. Полный интеграл проверяет сам планировщик.
            flight['min_before'] = min(math.hypot(*r['row'][4][:2]) for r in path[start:a+1])*.01
            flight['min_after'] = min(math.hypot(*r['row'][4][:2]) for r in path[b:end+1])*.01
            if j:
                # Следующий толчок с тех же четырёх захватов.
                for r in path[start:a+1]:
                    assert sorted(r['row'][8]) == [0, 2, 4, 6]
                    assert all(math.dist(r['feet'][i], path[start]['feet'][i]) < .001 for i in r['row'][8])
        # Один присед на опорную фазу. В полёте вершина дуги естественна.
        basins = []
        if linked:
            assert sorted(report['steps']) == sorted(report['tailSteps']) == [0, 2, 4, 6]
            assert report['handoff'] < flights[0]['lift'] < flights[0]['touch'] < report['walkOut']
        for first, last in zip([report.get('handoff', 0)]+[f['touch'] for f in flights],
                               [f['lift'] for f in flights]+[report.get('walkOut', len(path)-1)]):
            z = [a['row'][2][2] for a in path[first:last+1]]
            low = z.index(min(z))
            assert all(b <= a+.001 for a, b in zip(z[:low], z[1:low+1])), (case, first, last, z)
            assert all(b+.001 >= a for a, b in zip(z[low:], z[low+1:])), (case, first, last, z)
            basins.append([first, first+low, last, z[0], z[low], z[-1]])
        report['basins'] = basins
    arrival = report.setdefault('arrival', row)
    if min(row[0]-arrival[0], row[1]-arrival[1]) < .6:
        return False
    report.update(rest=row, tags=list(body.tags))
    phase, mark = 'return_arena', row[0]
    press(w, 'BackSpace')
    return False


def block_pose(row, s, along, depth, lip=155.):
    """Переворот корпуса измеряется отдельно от положения центра относительно кромки."""
    at = body.get_editor_property('Shell').get_world_location()-origin
    normal = body.get_actor_up_vector()
    dist = at.dot(along)-lip
    h = at.z+105.
    tangent = u.Vector(0., 0., 1.).cross(along)
    if corner_block:
        # Перед зацепом смещение над треугольником трёх опор. К моменту
        # переворота снова проверить исходную плоскость движения.
        limit = 24.05 if dist < -80. and h > 0. and abs(normal.dot(along)) < .0001 else .05
        assert abs(at.dot(tangent)) < limit
    x, z = max(0., dist), max(0., h)+min(0., h+depth)
    expected = math.degrees(math.atan2(x, z))
    actual = math.degrees(math.atan2(normal.dot(along), normal.z))
    radius = math.hypot(x, z)
    stepping = report['case'] == 'blockthreshold'
    report['blockMotion'] = 'Step' if stepping else 'TurnOver'
    report.setdefault('arc', []).append([row[0], row[1], dist, h, expected, actual, radius,
                                          row[7], row[8], s.angular_velocity.dot(tangent)])
    if not stepping:
        # Проекции в плоскость переворота. Момент считаем в гнезде, а не
        # в неподвижной кисти. Регистрируем и кадры до отрыва задней пары.
        loads = []
        for k in row[8]:
            arm = roots[k].get_world_location()-origin-at
            force = s.socket_forces[k]+s.suspension_forces[k]
            tip = mounts[k].get_world_location()-origin
            loads.append([k, force.dot(along), force.z, .01*arm.cross(force).dot(tangent),
                          s.support_forces[k].length(), arm.dot(along), arm.z,
                          tip.dot(along)-lip, tip.z+105., tip.dot(tangent), s.tension_impulses[k],
                          s.suspension_forces[k].length(), (tip-at-arm).length()])
        report.setdefault('edgeDrive', []).append([len(report['arc'])-1, s.velocity.dot(along),
            s.velocity.z, loads, s.velocity.dot(tangent), s.selected_goal, at.dot(tangent)])
        if len(row[8]) == 2:
            # Роли определяются позже по смене опор. Для проверки уборки
            # нужна именно длина хорды в 3D, в том числе на боковом входе.
            tips = []
            for k in range(8):
                tip = mounts[k].get_world_location()
                delta = tip-origin
                tips.append([delta.dot(along)-lip, delta.z+105., (tip-roots[k].get_world_location()).length()])
            report.setdefault('edgeWrists', []).append([len(report['arc'])-1, tips])
            error, spans = check_moment(s, row[8], row)
            slots, points, _, forces = api.claw_contacts(body)
            assert sorted(slots) == sorted(row[8]*3) and not set(row[7]).intersection(slots)
            max_tip = residual = 0.
            for k in row[8]:
                wrist = mounts[k].get_world_location()
                socket = roots[k].get_world_location()
                tor = u.Vector(0., 0., 0.)
                for j, slot in enumerate(slots):
                    if slot == k:
                        tor += (points[j]-socket).cross(forces[j]*5684.)*.01
                        max_tip = max(max_tip, forces[j].length()*5684.)
                residual = max(residual, (tor-(wrist-socket).cross(u.Vector(0., 0., 98.))*.01).length())
            assert residual < .01, (row, residual)
            report.setdefault('edgeTwo', []).append([len(report['arc'])-1, error, residual, max_tip, spans])
    assert abs(normal.dot(tangent)) < .0001, report['arc'][-1]
    if -depth+.1 < h < -.1:
        report['wallFrames'] = report.get('wallFrames', 0)+1
    side = depth*.5 if 'two' in report['case'] else 155.
    if abs(h+side) < .5 and abs(dist-105.) < .05:
        assert (normal.dot(along) if stepping else -normal.z) > .9999, report['arc'][-1]
        report['side'] = row
    if depth-1. < -h-105. and dist < -lip+.1:
        assert normal.z > .9999, report['arc'][-1]
        report['below'] = row
    if report['case'] in ('blocktwoview', 'trailblock'):
        # Координаты опубликованных звеньев в плоскости поворота, без
        # восстановления изгибов из одних концов и без привязки к плану.
        view = report.setdefault('sectionView', [])
        # На T сохраняем и обе границы вращения с нулевой угловой
        # скоростью. Они могут оказаться ближе 0,11 с к соседнему кадру.
        if (report['case'] == 'trailblock' or not view or row[1]-view[-1][1] > .11 or row[7:9] != view[-1][2:4]
                or abs(s.angular_velocity.dot(tangent)) > .00001):
            legs = []
            for root in roots:
                frame = root.get_world_transform()
                chain = root.get_owner().get_editor_property('Points')
                offsets = [frame.transform_location(v)-origin for v in chain]
                legs.append([[round(v.dot(along)-lip, 2), round(v.z+105., 2),
                              round(v.dot(tangent), 2)] for v in offsets])
            view.append([len(report['arc'])-1, row[1], row[7], row[8], legs])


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
        if case == 'tether':
            u.SystemLibrary.execute_console_command(w, 'beholder.CheckTether')
            handover(s, api.gait_motion(body))
            logs = (home/'Saved/Logs/StrideParity.log').read_text(encoding='utf8', errors='replace')
            report['guide'] = [line.split('LogTemp: Display: ')[-1] for line in logs.splitlines()
                               if 'LogTemp: Display: Guide ' in line]
            assert report['guide'] and report['guide'][-1] == 'Guide check 1', report['guide'][-4:]
            return True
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
        if bounding:
            assert u.SystemLibrary.get_console_variable_float_value('beholder.LegForceRate') == 3500.
            u.SystemLibrary.execute_console_command(w, 'log LogTemp veryverbose')
            if linked:
                u.SystemLibrary.execute_console_command(w, 'beholder.JumpFromWalkCm '+str(trigger_cm.get(case, 2.)))
            if striding:
                if bound_test == 51:
                    press(w, 'LeftShift')
                press(w, 'Slash')
            elif bound_test in (43, 44, 45, 46, 47) or linked:
                if bound_test in (44, 46, 49):
                    press(w, 'LeftShift')
                if bound_test == 47 or linked:
                    press(w, 'LeftControl')
                press(w, 'Comma' if bound_test <= 44 or linked else 'Period')
            elif bound_test in (32, 33, 40, 41):
                if bound_test in (33, 40):
                    press(w, 'LeftShift')
                press(w, 'LeftBracket' if bound_test in (32, 33) else 'RightBracket')
            elif bound_test:
                u.SystemLibrary.execute_console_command(w, f'beholder.Stand {bound_test}')
            else:
                if series_only:
                    press(w, 'LeftShift')
                press(w, 'P')
            phase = 'load'
            return False
        if jumping:
            u.SystemLibrary.execute_console_command(w, 'log LogTemp verbose')
            if case == 'jumpcut':
                assert api.suppress_telekinesis(body, False)
                handover(s, api.gait_motion(body))
                s = api.gait_motion(body)
            goal = u.BeholderMotionGoal()
            goal.seconds, goal.jump = 1., True
            goal.orientation = body.get_actor_rotation()
            if hook_jump:
                deck = landing_face(w, case == 'jumpwall')
            forward = case in ('jumpforward', 'jumpwall', 'jumpaim', 'jumplate', 'jumpdeny', 'jumptwice',
                               'jumppush', 'jumpland', 'jumpcycle', 'jumpwish', 'jumpref')
            goal.center = origin+u.Vector(20. if forward else 0., 0.,
                                          70. if hook_jump else 0.)
            report['target'] = (goal.center-origin).to_tuple()
            report['origin'] = origin.to_tuple()
            if case == 'jumpref':
                # Цель задаётся один раз. Повторный расчёт должен произойти
                # при перемещении привязки, без второго запроса от наблюдателя.
                target = next(a for a in u.GameplayStatics.get_all_actors_of_class(w, u.TargetPoint)
                              if 'UEDPIE_' in a.get_path_name() and a.get_world() == w)
                target.set_actor_location_and_rotation(goal.center, u.Rotator(), False, True)
                goal.reference, goal.center = target, u.Vector()
            if case == 'jumpweak':
                assert not api.request_gait_motion(body, [goal])
                handover(s, api.gait_motion(body))
                report['refused'] = True
                return True
            assert api.request_gait_motion(body, [goal])
            chosen = api.gait_motion(body)
            handover(s, chosen)
            assert str(chosen.method) == 'Jump'
            report['scheduled'] = chosen.scheduled_seconds
            phase, mark = 'jump', now
        elif case in ('choice', 'redirect') or turn_order:
            assert api.suppress_telekinesis(body, case == 'redirect' or turn_order)
            goal = u.BeholderMotionGoal()
            goal.center, goal.seconds = origin+u.Vector(110. if case == 'redirect' else 24., 0., 0.), 1.
            if turn_order:
                u.SystemLibrary.execute_console_command(w, 'log LogTemp verbose')
                sign = 1. if case == 'ordertwist' else -1.
                goal.center = origin+u.Vector(84., 16.*sign, 0.)
                goal.orientation = u.Rotator(yaw=16.*sign)
                report['target'], report['yaw'] = (goal.center-origin).to_tuple(), goal.orientation.yaw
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
            if case in ('edge', 'field', 'stepcut', 'ceiling', 'rimcut', 'hang', 'course', 'roll', 'carrier', 'gapfield', 'blockfield'):
                toggle(w)
                phase = 'enable'
                return False
            if report['case'] == 'roadpairs':
                u.SystemLibrary.execute_console_command(w, 'beholder.CompareGroundPairs 1')
            if report['case'] in ('roadwalk', 'roadslow'):
                press(w, 'LeftControl')
                press(w, 'Three' if report['case'] == 'roadwalk' else 'Two')
            stand = {'block': 12, 'gap': 8, 'road': 11, 'bare': 11, 'surface': 11, 'bareedge': 13, 'loss': 9, 'steps': 6, 'trip': 15, 'split': 16, 'drop': 17,
                     'shove': 18, 'view': 5, 'walk': 5, 'rate': 5, 'noticeview': 6, 'barrier': 5, 'corner': 5}[case]
            if corner_block:
                assert u.SystemLibrary.get_console_variable_float_value('beholder.LegForceRate') == 3500.
                press(w, 'Eight')
            elif case == 'bareedge':
                press(w, 'Nine')
            elif vines:
                if report['case'] in ('vinedelay', 'vineabort'):
                    u.SystemLibrary.execute_console_command(w, 'beholder.VineDelayFrames 10000')
                press(w, 'L')
            elif trail_cut or report['case'] == 'trailblock':
                assert stand == 11 and u.SystemLibrary.get_console_variable_float_value('beholder.LegForceRate') == 3500.
                press(w, 'T')
            elif case == 'road':
                assert u.SystemLibrary.get_console_variable_float_value('beholder.LegForceRate') == 3500.
                u.SystemLibrary.execute_console_command(w, 'log LogTemp veryverbose')
                press(w, 'T')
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
        stand = {'blockfield': 12, 'gapfield': 8, 'edge': 13, 'rimcut': 13, 'field': 5, 'ceiling': 7, 'course': 11,
                 'roll': 10, 'carrier': 5, 'hang': 13, 'stepcut': 5}[case]
        if corner_block:
            assert u.SystemLibrary.get_console_variable_float_value('beholder.LegForceRate') == 3500.
            press(w, 'F')
        elif case == 'edge':
            press(w, 'G')
        else:
            u.SystemLibrary.execute_console_command(w, 'beholder.Stand '+str(22 if vines else stand))
        phase = 'load'
        return False
    if phase == 'load':
        actors = u.GameplayStatics.get_all_actors_with_tag(w, 'BeholderStand')
        if len(actors) != 2:
            assert now < 50.
            return False
        body, = [a for a in actors if a.get_class().get_name() == 'BP_BeholderEight_C']
        report['standBody'] = body.get_path_name()
        origin = body.get_actor_location()
        if corner_block:
            assert 'UEDPIE_' in body.get_path_name()
            test = report['case']
            if test == 'blockyaw':
                body.set_actor_rotation(u.Rotator(yaw=90.), False)
            if test == 'blockthreshold':
                body.set_editor_property('MaxStepAngle', 90.)
            if test == 'blockhook':
                # Выступ на стене перекрывает саму точку первого зацепа,
                # не мешая перенести треногу в соседнее свободное место.
                offset = u.Vector(155., -52., -280.)
                bump = block(w, origin+offset-u.Vector(11., 0., 0.), u.Vector(1., 0., 0.))
                bump.set_actor_scale3d(u.Vector(.012, .02, .02))
                assert (bump.get_actor_location()-origin-offset).length() < .01
                report['hookObstacle'] = offset.to_tuple()
            if 'two' in test or test in ('blockside', 'blockguard', 'blockshift'):
                slab, = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.StaticMeshActor)
                         if (a.get_actor_location()-origin-u.Vector(-295, 0, -275)).length() < .01]
                goal, = u.GameplayStatics.get_all_actors_with_tag(w, 'BeholderEdge')
                assert all(a.get_world() == w and 'UEDPIE_' in a.get_path_name() for a in (slab, goal))
                if test == 'blockguard':
                    slab.static_mesh_component.set_editor_property('component_tags', [])
                elif test == 'blockshift':
                    shift = u.Vector(12., 0., 0.)
                    assert slab.set_actor_location(slab.get_actor_location()+shift, False, True)
                    assert goal.set_actor_location(goal.get_actor_location()+shift, False, True)
                else:
                    side = test == 'blockside'
                    if side:
                        slab.set_actor_scale3d(u.Vector(8, 5.4, 3.1))
                        slab.set_actor_location(origin+u.Vector(0, -115, -260), False, False)
                    goal.set_actor_location_and_rotation(origin-u.Vector(0, 0, 520 if side else 550),
                                                         u.Rotator(pitch=180.), False, False)
        if bounding:
            pads = sorted((a for a in u.GameplayStatics.get_all_actors_of_class(w, u.StaticMeshActor)
                           if (a.get_actor_location()-origin).length() < (2900 if bound_test == 45 or striding else 1900 if run_up or bound_test in (44, 47) else 1200) and a.get_actor_enable_collision()
                           and a.static_mesh_component.get_collision_enabled() != u.CollisionEnabled.NO_COLLISION),
                          key=lambda a: a.get_actor_location().x)
            if bound_test in (44, 47):
                c, half = pads[0].get_actor_bounds(True)
                banks = []
                for pad in pads:
                    pos, size = pad.get_actor_bounds(True)
                    banks.append([pos.x-size.x-origin.x, pos.x+size.x-origin.x, pos.z+size.z-c.z-half.z])
                assert len(banks) == 4
                for j, bank in enumerate(banks):
                    height = [0., 30., -15., 15.][j] if bound_test == 44 else 0.
                    assert math.dist(bank, [[-300., 285., 690., 1150.][j], [135., 490., 900., 1600.][j], height]) < .001
                report.update(banks=banks, goalCm=1300.)
                edges = [banks[-1][1], banks[0][0]]
            elif series_only and not run_up:
                if bound_test == 46:
                    slab = max(pads, key=lambda a: a.get_actor_bounds(True)[1].x)
                    pads.remove(slab)
                    bars = []
                    for pad in pads:
                        pos, size = pad.get_actor_bounds(True)
                        bars.append([pos.x-origin.x, size.x, pos.z+size.z-origin.z+267.])
                    assert len(bars) == 3
                    for j, bar in enumerate(bars):
                        assert math.dist(bar, [[225., 600., 1065.][j], 10., 75.+40.*j]) < .001
                    report['bars'] = bars
                    pads = [slab]
                slab, = pads
                c, half = slab.get_actor_bounds(True)
                edges = [c.x+half.x-origin.x, c.x-half.x-origin.x]
                assert edges[0] >= 1500. and edges[1] < -200.
                report['goalCm'] = 5000. if bound_test == 45 or striding else 1300.
                assert edges[0] >= report['goalCm']+200.
            else:
                if bound_test == 31:
                    ridge = pads.pop(1)
                    assert abs(ridge.get_actor_location().x-origin.x-300.) < .01
                    mid, extent = ridge.get_actor_bounds(True)
                    report['ridgeCm'] = mid.z+extent.z-origin.z+267.
                    assert abs(report['ridgeCm']-155.) < .01
                left, right = [a.get_actor_bounds(True) for a in pads]
                edges = [c.x+sign*half.x-origin.x for (c, half), sign in zip((left, right), (1, -1))]
                gap, lip, finish = 300., 150., 600.
                if bound_test == 32:
                    gap, lip, finish = 150., 175., 410.
                elif bound_test == 43:
                    gap, lip, finish = 130., 380., 610.
                elif linked:
                    gap, lip, finish = 90., 310., 650.
                elif bound_test and bound_test >= 33:
                    gap = gap_sizes[bound_test-(38 if run_up else 33)]
                    lip = 850. if run_up else 150.
                    finish = gap+(1000. if run_up else 260. if gap >= 400 else 300.)
                assert abs(edges[1]-edges[0]-gap) < .001 and abs(left[0].z+left[1].z-right[0].z-right[1].z) < .001
                assert abs(edges[0]-lip) < .001
                report['goalCm'] = finish
                c, half = left
            report['startHeightCm'] = origin.z-c.z-half.z
            assert abs(report['startHeightCm']-(105. if bound_test in (32, 43) or linked or striding else 267.)) < .001
            report['edges'] = edges
            if case == 'boundblock':
                obstacle = block(w, origin, up)
                obstacle.set_actor_scale3d(u.Vector(.35, 4., 4.))
                obstacle.set_actor_location_and_rotation(origin+u.Vector(300., 0., -70.), u.Rotator(), False, True)
                report['block'] = (obstacle.get_actor_location()-origin).to_tuple()
            if case == 'boundweak':
                pads[1].set_editor_property('tags', ['BeholderKnown'])
                pads[1].static_mesh_component.set_editor_property('component_tags', ['BeholderStrengthN=55'])
                assert api.knows_support(body, pads[1])
            if case == 'boundlost':
                pads[1].set_actor_enable_collision(False)
            if case == 'boundairloss':
                deck = pads[1]
        if report['case'] in walk_starts:
            finish, = u.GameplayStatics.get_all_actors_with_tag(w, 'BeholderWalkFinish')
            start_point, = u.GameplayStatics.get_all_actors_with_tag(w, 'BeholderWalkStart')
            assert all('UEDPIE_' in a.get_path_name() and a.get_world() == w for a in (finish, body))
            assert not body.get_editor_property('StanceValid')
            finish.set_editor_property('tags', list(finish.get_editor_property('tags'))+['BeholderLaneProbe'])
            begin = start_point.get_actor_location()+u.Vector(*walk_starts[report['case']])
            assert body.set_actor_location(begin, False, True)
            report['entry'] = (begin-origin).to_tuple()
        if report['case'] == 'courseshift':
            # Сдвинуть только выходную грань последнего уступа на 6 см
            # в сторону дороги, сохранив стык с предыдущим уступом.
            lip, = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.StaticMeshActor)
                    if (a.get_actor_location()-origin-u.Vector(7730., 0., -65.)).length() < .1]
            assert 'UEDPIE_' in lip.get_path_name() and lip.get_world() == w
            scale = lip.get_actor_scale3d()
            assert abs(scale.x-3.1) < .001
            lip.set_actor_scale3d(u.Vector(3.16, scale.y, scale.z))
            lip.set_actor_location(origin+u.Vector(7733., 0., -65.), False, True)
            report['shifted'] = (lip.get_actor_location()-origin).to_tuple()
            assert abs(report['shifted'][0]-7733.) < .01
        if vines and (anchor_turn or report['case'] in ('vineweak', 'vineblock', 'vineloss', 'vineshift', 'vinefuture', 'vineswap')):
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
            if report['case'] in ('vineloss', 'vinefuture'):
                deck = roof
            if report['case'] == 'vineswap':
                # На ближней панели останутся все четыре нагруженные кисти.
                # У дальней меняется только объект, а не высота или прочность.
                planes = [block(w, origin, up), block(w, origin, up)]
                planes[1].set_actor_enable_collision(False)
                for panel, lo, hi in ((roof, -305., 600.), (planes[0], 600., 1805.), (planes[1], 600., 1805.)):
                    panel.set_actor_scale3d(u.Vector((hi-lo)/100., 4.6, .2))
                    panel.set_actor_location_and_rotation(
                        origin+u.Vector((lo+hi)/2., 0., 142.), u.Rotator(), False, True)
                    panel.static_mesh_component.set_editor_property('component_tags', ['BeholderPierce=3'])
                    panel.set_editor_property('tags', ['BeholderKnown'])
                assert planes[0].get_actor_location() == planes[1].get_actor_location()
            if anchor_turn:
                # Разбить исходную плиту до первого шага. У правой передней
                # лапы своя опора, остающаяся на месте при потере остальных.
                planes = [block(w, origin, up), block(w, origin, up)]
                for panel, low, high, y in ((roof, 240., 1805., -115.),
                                            (planes[0], -305., 240., -115.),
                                            (planes[1], -305., 1805., 115.)):
                    panel.set_actor_scale3d(u.Vector((high-low)/100., 2.3, .2))
                    panel.set_actor_location_and_rotation(
                        origin+u.Vector((low+high)/2., y, 142.), u.Rotator(), False, True)
                    panel.static_mesh_component.set_editor_property('component_tags', ['BeholderPierce=3'])
                    panel.set_editor_property('tags', ['BeholderKnown'])
        if case == 'surface':
            finish, = u.GameplayStatics.get_all_actors_with_tag(w, 'BeholderWalkFinish')
            assert 'UEDPIE_' in finish.get_path_name() and finish.get_world() == w
            finish.static_mesh_component.set_mobility(u.ComponentMobility.MOVABLE)
            finish.set_actor_enable_collision(False)
            finish.set_editor_property('tags', list(finish.get_editor_property('tags'))+['BeholderShortTrail'])
            finish.set_actor_location(origin+u.Vector(48., 0., 0.), False, True)
            assert (finish.get_actor_location()-origin-u.Vector(48., 0., 0.)).length() < .01
        if case in ('corner', 'stepcut') or report['case'] in walk_targets:
            navigator, = [a for a in actors if a != body]
            target, = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.TargetPoint)
                       if (a.get_actor_location()-origin-u.Vector(2000, 0, 0)).length() < .1]
            assert 'UEDPIE_' in target.get_path_name() and navigator.get_world() == w
            # Теперь вся открытая прямая проходится без затрат поля.
            # Оставить короткую цель для проверки отключения под нагрузкой.
            distance = walk_targets[report['case']] if case == 'walk' else {'corner': 20., 'stepcut': 154.}[case]
            target.set_actor_location(origin+u.Vector(distance, 0., 0.), False, True)
            report['target'] = (target.get_actor_location()-origin).to_tuple()
            if report['case'] == 'duck':
                slab = block(w, origin, up)
                slab.set_actor_scale3d(u.Vector(2., 6., .2))
                slab.set_actor_location_and_rotation(origin+u.Vector(440., 0., 20.), u.Rotator(), False, True)
                report['block'] = (slab.get_actor_location()-origin).to_tuple()
            if report['case'] == 'ledge55':
                slab = block(w, origin, up)
                slab.set_actor_scale3d(u.Vector(2., 5., .55))
                slab.set_actor_location_and_rotation(origin+u.Vector(240., 0., -77.5), u.Rotator(), False, True)
                report['block'] = (slab.get_actor_location()-origin).to_tuple()
        if case == 'barrier' or detour:
            # Перекрыть полосу целиком перед дальней целью на 20 м.
            wall, = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.StaticMeshActor)
                     if (a.get_actor_location()-origin-u.Vector(0, 424, 0)).length() < .1]
            assert 'UEDPIE_' in wall.get_path_name() and wall.get_world() == w
            wall.set_actor_scale3d(u.Vector(.4, 15., 15.))
            wall.set_actor_location(origin+u.Vector(164., 0., 0.), False, True)
            wall.static_mesh_component.set_collision_profile_name('BlockAll')
            if detour:
                # Оба локальных выхода (6 и 8 м) внутри сплошной стены.
                # Боковые полосы продолжают пол до Y=±720 см.
                wall.set_actor_scale3d(u.Vector(9., 5.6, 15.))
                wall.set_actor_location(origin+u.Vector(594., 0., 0.), False, True)
                planes = []
                for sign in (-1., 1.):
                    side = block(w, origin, up)
                    side.set_actor_scale3d(u.Vector(26., 4.5, .2))
                    side.set_actor_location_and_rotation(origin+u.Vector(1000., sign*495., -115.),
                                                         u.Rotator(), False, True)
                    side.set_editor_property('tags', ['BeholderKnown'])
                    planes.append(side)
                if report['case'] == 'farmirror':
                    planes[1].set_actor_enable_collision(False)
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
    if corner_block and report['case'] == 'blockguard' and body.actor_has_tag('StandFailed'):
        assert (body.get_actor_location()-origin).length() < .001
        assert len(api.claw_contacts(body)[0]) == 12 and body.get_editor_property('StanceValid')
        report['refused'] = True
        return True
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
            if (report['case'] == 'roadwalklate' and 'chosen' not in report
                    and body.get_editor_property('GaitActive') and api.gait_motion(body).elapsed > 1.):
                report['chosen'] = now
                press(w, 'LeftControl')
                press(w, 'Three')
            return False
        if bounding and not body.actor_has_tag('BoundRefused'):
            stance = api.gait_motion(body)
            if str(stance.method) != ('Walk' if linked or striding else 'Bound') or ((linked or striding) and stance.selected_goal != 0):
                # В NullRHI за время фонового подбора могут пройти сотни
                # секунд мира. Пока нет команды, проверяем неизменность стойки.
                assert time.monotonic()-report.setdefault('waitStart', time.monotonic()) < 50.
                assert (body.get_actor_location()-origin).length() < .001
                assert sorted(stance.planted_slots) == [0, 2, 4, 6] and stance.velocity.length() < .001
                return False
            if 'waitStart' in report:
                report['waitSeconds'] = time.monotonic()-report.pop('waitStart')
        phase = 'run'
    if phase == 'return_arena':
        assert now-mark < 15.
        if now-mark > 3.:
            # Сборка мусора может уже отвязать Python-обёртку от UObject.
            # Проверять выгрузку по сцене, не передавая мёртвую ссылку в UE.
            assert not u.GameplayStatics.get_all_actors_with_tag(w, 'BeholderStand')
            assert all(a.get_path_name() != report['standBody']
                       for a in u.GameplayStatics.get_all_actors_of_class(w, u.Actor))
            if bounding:
                assert abs(u.GameplayStatics.get_global_time_dilation(w)-1.) < 1.e-6
            report['unloaded'] = now
            return True
        return False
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
    if 'frameTimes' in report:
        report['frameTimes'][-1].append(s.elapsed)
    p = body.get_actor_location()-origin
    swing = list(api.swing_slots(body))
    if case == 'road':
        report['swings'] += len(set(swing)-set(last_swing))
        if s.selected_goal <= 1 and (report['frames'] == 1 or 1980. < p.x < 2010.):
            report.setdefault('entry', []).append(dict(
                world=now, elapsed=s.elapsed, x=p.x, v=s.velocity.to_tuple(),
                heads=[(m.get_world_location()-origin).to_tuple() for m in mounts],
                forces=[v.to_tuple() for v in s.socket_forces],
                handV=[v.to_tuple() for v in s.hand_velocities]))
    elif set(swing)-set(last_swing):
        report['swings'] += 1
    row = [now, s.elapsed, p.to_tuple(), s.velocity.to_tuple(), s.system_velocity.to_tuple(),
           s.coupled_hands, s.field_spent, swing, list(s.planted_slots), str(s.method), s.selected_goal]
    if live_block and 'blocked' in report:
        # Все варианты подшага перекрыты. Ошибка должна попасть владельцу ровно один раз.
        assert now-report['blocked'][0] < 3. and not s.reached, row
        if not body.actor_has_tag('StandFailed'):
            return False
        assert not body.get_editor_property('GaitActive') and body.get_editor_property('GaitResult') == -2
        assert body.get_editor_property('GaitCommandSerial') == report.setdefault(
            'failedSerial', body.get_editor_property('GaitCommandSerial'))
        handover(before, s)
        assert list(s.support_forces) == list(before.support_forces)
        assert row[2] == report['blocked'][2] and len(row[8]) == 3 and s.velocity.length() > .01
        report['rows'].append(row)
        report['observed'] = now-report.setdefault('failedAt', now)
        if report['observed'] >= 1.:
            forecasts(w, True)
            return True
        return False
    if case == 'road':
        assert s.suppressed and not s.field_spent and not s.contact_force.length()
        playback = u.GameplayStatics.get_global_time_dilation(w)
        if report['case'] not in ('roadvary', 'roadnormal'):
            assert abs(playback-1.) < 1.e-6
        if report['case'] == 'roadview':
            key = ('steps' if 2350. < p.x < 2450. else 'join' if s.selected_goal == 1 and p.x < 2005.
                   else 'flight' if not row[8] else row[9] if 25. < p.x < 1600. else '')
            if key and key not in report.setdefault('seen', []):
                report['seen'].append(key)
                capture(w, row)
        if report['case'] == 'roadslow':
            # Обычный поверхностный шаг: кисть при касании может иметь
            # нулевую реакцию. ClawContacts перечисляет нагруженные тройки.
            assert row[9] == 'Walk' and len(row[7]) <= 1
            slots, _, _, _ = api.claw_contacts(body)
            loaded = [i for i in row[8] if s.support_forces[i].length()]
            assert sorted(slots) == sorted(loaded*3), (list(slots), loaded, row)
        elif 'through' not in report:
            path = report.setdefault('straight', [])
            here = motion_sample(s, row, playback)
            stride_contacts(here, s, row)
            if path and not s.velocity.length() and not p.length() and not swing:
                path[-1] = here
            else:
                path.append(here)
            if report['case'] == 'roadnormal':
                pc = u.GameplayStatics.get_player_controller(w, 0)
                if len(path) in (4, 12):
                    press(w, 'O')
                if len(path) == 7:
                    assert playback == .25
                    report['tracking'] = pc.get_view_target().get_path_name()
                    press(w, 'C')
                if len(path) == 10:
                    report['free'] = pc.get_view_target().get_path_name()
                    assert report['free'] != report['tracking']
                    press(w, 'C')
                if len(path) == 16:
                    assert playback == 1. and pc.get_view_target().get_path_name() == report['tracking']
    if plate:
        axis = body.get_actor_up_vector()
        report.setdefault('plate', []).append([now, s.elapsed, p.x, p.z, math.atan2(axis.x, axis.z),
                                                s.angular_velocity.y, row[8], row[7], row[9], s.field_spent])
        assert not body.actor_has_tag('StandCaught'), row
        if report['case'] in ('edgecut', 'bareedgestop', 'edgeback'):
            back = report['case'] == 'edgeback'
            if ('disturbed' not in report and p.x >= 205. and set(row[8]) == {4, 5, 6, 7}
                    and not swing and (s.velocity.z > 0. if back else s.velocity.z < 0.)):
                report['disturbed'] = row
                if case == 'bareedge':
                    u.SystemLibrary.execute_console_command(w, 'beholder.TestNoForecast 2')
                else:
                    sample(body, s)
                    assert api.suppress_telekinesis(body, True)
                    cut = api.gait_motion(body)
                    handover(s, cut)
                    s = cut
                    assert s.suppressed and not s.field_spent
            elif case == 'bareedge' and 'disturbed' in report and 'released' not in report:
                u.SystemLibrary.execute_console_command(w, 'beholder.TestNoForecast 0')
                report['released'] = row
    if (phase == 'idle_loss' or case == 'road' or reach_from_hook or detour or turn_order or swing != last_swing or not report['rows'] or now-report['rows'][-1][0] >= .25 or
            body.actor_has_tag('StandFailed') or body.actor_has_tag('StandComplete') or
            row[-2:] != report['rows'][-1][-2:]):
        report['rows'].append(row)
    last_swing = swing
    assert not body.actor_has_tag('StandFailed'), row
    if case == 'edge' and 'disturbed' in report:
        if now > report['disturbed'][0]:
            assert s.suppressed and not s.field_spent
    elif case in ('field', 'edge', 'ceiling', 'course', 'roll', 'carrier'):
        assert not s.suppressed
    if case in ('bare', 'bareedge'):
        if not (trail_cut and 'enabled' in report):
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
        if corner_block or case in ('bare', 'course') and 9 <= s.selected_goal <= 12:
            peak = report.setdefault('edgeImpulseResidual', [0., 0.])
            peak[0] = max(peak[0], delta.length())
            peak[1] = max(peak[1], spin.length())
    old = (s.elapsed, list(s.socket_forces), s.linear_impulse, s.velocity, s.angular_impulse, s.angular_velocity)
    if corner_block:
        assert s.suppressed == (case == 'block') and len(s.planted_slots) >= 2
        # Не проводить весь лимит серии в повторном поиске из одной стойки.
        if not report.get('arc') or swing or s.velocity.length() > .001:
            report['advancedAt'] = now
        assert now-report['advancedAt'] < 90., ('план перехода не принят', row)
        side = report['case'] == 'blockside'
        block_pose(row, s, u.Vector(0.,1.,0.) if side else u.Vector(1.,0.,0.), 310. if side else 340.,
                   167. if report['case'] == 'blockshift' else 155.)
        if body.actor_has_tag('StandComplete'):
            two = 'two' in report['case'] or side
            assert 'side' in report and ('below' in report) == two
            if report['case'] in ('blockvary', 'blockvaryfield'):
                assert report['maxDt'] > 3.*report['minDt']
            assert p.length() < .01 and not swing and sorted(s.planted_slots) == [0, 2, 4, 6]
            assert body.get_actor_up_vector().z > .9999
            assert s.velocity.length() < .001 and s.angular_velocity.length() < .0001
            assert not report['repeats'] and report['case'] != 'blockguard'
            report['finish'] = row
            return True
        return False
    if bounding:
        if case == 'bounddecline' and 'declined' not in report and row[7] and p.x > 2.:
            # Запрос на слишком высокую преграду отвергается ещё до
            # подбора. Наблюдать тот же взмах вплоть до второй команды.
            goal = u.BeholderMotionGoal()
            goal.center = origin+u.Vector(650., 0., 0.)
            goal.jump = goal.pounce = True
            goal.bounds = 1
            goal.walk_after = 140.
            goal.flight_height = 500.
            goal.seconds = 1.
            assert not api.request_gait_motion(body, [goal])
            after = api.gait_motion(body)
            assert after.elapsed == s.elapsed and str(after.method) == 'Walk'
            for field in ('velocity', 'angular_velocity', 'linear_impulse', 'angular_impulse',
                          'planted_slots', 'hand_velocities', 'socket_forces', 'support_forces'):
                assert getattr(s, field) == getattr(after, field), field
            report['declined'] = row
        if case == 'boundairloss' and 'drop' in report:
            return lost_landing(w, s, row)
        ready = bound_frame(w, s, row)
        if case == 'boundairloss' and not row[8] and report.get('flights'):
            assert 'UEDPIE_' in deck.get_path_name() and deck.get_world() == w
            deck.set_actor_enable_collision(False)
            report['drop'] = row
        return ready
    if detour:
        assert s.suppressed and s.field_spent == 0. and not report['repeats'], row
        # Положение треноги — среднее трёх ударных точек, а не центр глаза.
        # Хранить по одному снимку на опорный квадрат, включая выход из поворота.
        squares = report.setdefault('squares', [])
        # До набора реакции уже посаженная кисть ещё не входит в ClawContacts.
        if (not swing and row[8] == [0, 2, 4, 6] and sorted(previous) == row[8]
                and (not squares or squares[-1]['beat'] != report['swings'])):
            assert all(len(previous[k]) == 3 for k in row[8]), row
            tips = [[(v-origin).to_tuple() for v in previous[k]] for k in row[8]]
            squares.append(dict(beat=report['swings'], time=now, center=p.to_tuple(), tips=tips))
        if report['case'] == 'farswap' and 'lost' not in report and abs(p.y) > 45.:
            assert abs(p.y) < 90. and abs(p.x) < 10., row
            # Убираем ещё не занятую полосу впереди, оставляя вторую.
            planes[int(p.y > 0.)].set_actor_enable_collision(False)
            report['lost'] = row
        if 144. <= p.x <= 1044.:
            assert abs(p.y) > 330., row
            if report['case'] == 'farswap':
                assert p.y*report['lost'][2][1] < 0., row
            if report['case'] == 'farmirror':
                assert p.y < 0., row
            report.setdefault('around', row)
        if body.actor_has_tag('StandComplete'):
            assert 'around' in report and math.dist(p.to_tuple(), (2000., 0., 0.)) < .11
            assert not swing and row[8] == [0, 2, 4, 6] and s.velocity.length() < .001
            assert s.angular_velocity.length() < .0001 and all(v.length() < .001 for v in s.hand_velocities)
            arrival = report.setdefault('arrival', row)
            if min(now-arrival[0], s.elapsed-arrival[1]) < .5:
                return False
            report['rest'] = row
            return True
    if jumping:
        assert now-mark < 30. and not report['repeats'], row
        report.setdefault('path', []).append(row)
        assert str(s.method) == 'Jump', row
        if (case in ('jumppush', 'jumpcycle') and 'changed' not in report and 'air' not in report and
                p.z < -6. and s.velocity.z > 1.):
            report['accepted'] = redirect_jump(s, row, (16., 4., 0.), 'changed')
            assert report['accepted']
        if (case in ('jumpland', 'jumpcycle') and 'catch' in report and 'afterCatch' not in report and
                s.velocity.z < -1. and max(v.length() for v in s.support_forces) > 100.):
            report['landAccepted'] = redirect_jump(s, row, (18., -6., 0.), 'afterCatch')
            assert report['landAccepted']
        if not s.planted_slots:
            assert not s.contact_force.length() and not previous
            a = report.setdefault('air', row)
            if 'brake' in report:
                b = report['brake']
                expected = min(0., b[4][2]+196.*(s.elapsed-b[1]))
                assert not s.suppressed and s.field_force.z >= 5684.-.001 and s.system_velocity.z > b[4][2], row
                assert abs(s.system_velocity.z-expected) < .002, row
                report.setdefault('slower', row)
            else:
                assert not s.field_spent
                assert (s.system_velocity-u.Vector(*a[4])+up*(980.*(s.elapsed-a[1]))).length() < .002, row
            report.setdefault('free', []).append([s.elapsed, s.system_center.to_tuple(), s.system_velocity.to_tuple()])
            if case == 'jumpref' and 'changed' not in report:
                report['changed'] = row
                report['beforeSerial'] = body.get_editor_property('GaitCommandSerial')
                target.set_actor_location_and_rotation(origin+u.Vector(12., 6., 0.), u.Rotator(yaw=4.), False, True)
                report['target'] = (target.get_actor_location()-origin).to_tuple()
                report['requestedRotation'] = target.get_actor_rotation().to_tuple()
                handover(s, api.gait_motion(body))
                assert body.get_editor_property('GaitCommandSerial') == report['beforeSerial']
            elif case == 'jumpref':
                assert body.get_editor_property('GaitCommandSerial') == report['beforeSerial']+1
                report.setdefault('resumed', row)
            if (case in ('jumpaim', 'jumplate', 'jumpdeny', 'jumptwice', 'jumpwish') and 'changed' not in report and
                    (case != 'jumplate' or s.system_velocity.z < 0.)):
                delta = (12., -6. if case == 'jumplate' else 6., 400. if case == 'jumpdeny' else 0.)
                report['accepted'] = redirect_jump(s, row, delta, 'changed')
                assert report['accepted'] == (case != 'jumpdeny')
            elif case == 'jumptwice' and 'again' not in report and s.system_velocity.z < 0.:
                assert redirect_jump(s, row, (14., -4., 0.), 'again')
            elif case == 'jumpcycle' and 'again' not in report:
                assert redirect_jump(s, row, (12., -2., 0.), 'again')
            if case == 'jumplost' and 'removed' not in report:
                assert s.suppressed and not api.knows_support(body, deck)
                report['removed'] = row
                deck.set_actor_enable_collision(False)
                handover(s, api.gait_motion(body))
            if case == 'jumpcut' and 'cut' not in report:
                assert not s.suppressed and api.suppress_telekinesis(body, True)
                handover(s, api.gait_motion(body))
                report['cut'] = row
            if case == 'jumpreturn' and s.system_velocity.z < 0. and 'brake' not in report:
                assert s.suppressed and api.suppress_telekinesis(body, False)
                handover(s, api.gait_motion(body))
                report['brake'] = row
        elif 'air' not in report:
            assert set(s.planted_slots) == {0, 2, 4, 6}
            report['low'] = min(p.z, report.get('low', 0.))
            report['launch'] = row
            report['thrust'] = max(v.length() for v in s.support_forces)
        elif 'catch' not in report:
            assert report['low'] < -5. and report['launch'][3][2] > 0. and report['thrust'] < .001
            assert all(s.hand_velocities[i].length() < .001 and s.support_forces[i].length() < .001
                       for i in s.planted_slots), row
            assert len(s.planted_slots) >= 4
            if 'brake' in report:
                b = report['brake']
                assert abs(s.system_velocity.z-min(0., b[4][2]+196.*(s.elapsed-b[1]))) < .002, row
            else:
                assert s.velocity.z < 0.
            if case == 'jumplost':
                assert 'removed' in report and set(s.planted_slots) == {0, 2, 4, 6}
            elif hook_jump:
                assert any(i%2 for i in s.planted_slots)
                assert api.knows_support(body, deck)
                report['hooks'] = {i: (mounts[i].get_world_location()-origin).to_tuple()
                                    for i in s.planted_slots if i%2}
            report['catch'] = row
        if 'removed' in report:
            assert not api.knows_support(body, deck) and not any(i%2 for i in s.planted_slots)
        if 'cut' in report and now > report['cut'][0]:
            assert s.suppressed and not s.field_spent
        if 'hooks' in report:
            report['hookLoad'] = max(report.get('hookLoad', 0.),
                                      sum(s.support_forces[i].z for i in report['hooks']))
        if s.reached:
            assert 'catch' in report and (p-u.Vector(*report['target'])).length() < .001
            if case == 'jumptwice':
                assert report['changed'][4][2] > 0. > report['again'][4][2]
            if case in ('jumppush', 'jumpcycle'):
                assert report['changed'][1] < report['launch'][1]
            if case in ('jumpland', 'jumpcycle'):
                assert report['catch'][1] < report['afterCatch'][1]
            if 'requestedRotation' in report:
                report['restRotation'] = body.get_actor_rotation().to_tuple()
                assert math.dist(report['requestedRotation'], report['restRotation']) < .001
            if case == 'jumpreturn':
                assert 'slower' in report
            if case == 'jumpcut':
                assert 'cut' in report
            if 'hooks' in report:
                assert report['hookLoad'] > 100. and all(i in previous for i in report['hooks'])
            assert s.velocity.length() < .001 and s.angular_velocity.length() < .0001
            assert all(v.length() < .001 for v in s.hand_velocities)
            report.setdefault('stopped', row)
            if s.elapsed-report['stopped'][1] >= .5:
                report['held'] = row
                return True
        return False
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
        if (p.x > 62. and 'quiet' not in report and report['case'] not in ('gapdamp', 'gap', 'gapfield')
                and not (vines or realtime or moving_clock)):
            u.SystemLibrary.execute_console_command(w, 'log LogTemp display')
            report['quiet'] = now
        assert now < 650. and report['repeats'] < 3, row
        if anchor_turn:
            return last_hook(s, row)
        if str(s.method) == 'Brachiation':
            swing_frame(w, s, row)
        if on_approach and (p.x > (237. if report['case'] == 'vineswap' else 207.) or 'injected' in report):
            test = report['case']
            if 'injected' not in report:
                report['injected'] = row
                if test == 'vineabort':
                    press(w, 'BackSpace')
                    phase, mark = 'return_arena', now
                    return False
                if test == 'vineturnoff':
                    assert not s.suppressed and api.suppress_telekinesis(body, True)
                    handover(s, api.gait_motion(body))
                if test == 'vinefuture':
                    deck.set_actor_enable_collision(False)
                if test == 'vineswap':
                    assert all((mounts[i].get_world_location()-origin).x < 590. for i in row[8])
                    assert planes[0].get_actor_enable_collision() and not planes[1].get_actor_enable_collision()
                    planes[0].set_actor_enable_collision(False)
                    planes[1].set_actor_enable_collision(True)
                    assert not planes[0].get_actor_enable_collision() and planes[1].get_actor_enable_collision()
                    handover(s, api.gait_motion(body))
                    report['replacement'] = [a.get_path_name() for a in planes]
                if test == 'vinenew':
                    step = u.BeholderMotionGoal()
                    step.center, step.seconds = body.get_actor_location()+up*8., 4.
                    assert api.request_gait_motion(body, [step]), row
                    handover(s, api.gait_motion(body))
                    report['target'] = (step.center-origin).to_tuple()
                return False
            assert not report['repeats'] and not report.get('arcs'), row
            if test == 'vinefuture':
                assert not any(i%2 for i in s.planted_slots), row
                assert now-report['injected'][0] < 6., row
                if s.elapsed-report['injected'][1] >= 1.35:
                    assert 'Live physics constraint at' not in (home/'Saved/Logs/StrideParity.log').read_text(
                        encoding='utf8', errors='replace')
                    report['lost'] = row
                    return True
            elif test == 'vinenew':
                assert now-report['injected'][0] < 20.
                if s.reached and (p-u.Vector(*report['target'])).length() < .01:
                    report['newGoal'] = row
                    return True
            elif p.x > 260.:
                assert s.suppressed and s.elapsed > report['injected'][1]
                report['walked'] = row
                return True
        if redirecting and 'redirect' in report and now > report['redirect'][0]:
            assert s.selected_goal == 0 and s.suppressed and not report['repeats']
            assert now-report['redirect'][0] < 16. and len(report['arcs']) == 1
            if str(s.method) == 'Stance':
                report.setdefault('redirected', row)
            if s.reached:
                assert 'caught' in report['arcs'][0]
                if report['case'] == 'vineturn':
                    assert abs(body.get_actor_rotation().yaw-10.) < .01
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
                if report['case'].startswith('vinewish'):
                    assert 'refusedStep' in report
                if report['case'] == 'vineview':
                    assert len(report['images']) == 8 and all((home/f).stat().st_size > 1000 for f in report['images'])
            distance = (p-u.Vector(1500. if vines else 900., 0., 0.)).length()
            assert planted == {0, 2, 4, 6} and distance < .1, row
            assert report['case'] != 'gapcut' or 'cut' in report
            assert not gap_fault or 'resumed' in report
            if report['case'] in ('gaprest', 'gap', 'gapfield', 'gapvary') or vines or realtime or moving_clock:
                # Навигатор достиг точки. Это ещё не означает, что остаток
                # тормозной тяги уравновешен после передачи управления.
                arrival = report.setdefault('arrival', row)
                assert now-arrival[0] < 15. and s.elapsed > old_elapsed and not swing, row
                report['postDistance'] = max(report.get('postDistance', 0.), distance)
                quiet = (s.velocity.length() < .001 and s.angular_velocity.length() < .0001 and
                         all(v.length() < .001 for v in s.hand_velocities) and
                         api.drive_acceleration(body).length() < .01 and api.drive_moment(body).length() < .001)
                assert quiet and row[9] != 'Swing', row
                if report['case'] in ('vinefield', 'gapfield') or moving_clock:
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
        if turn_order:
            yaw = body.get_actor_rotation().yaw
            report.setdefault('heading', []).append([now, yaw, s.angular_velocity.z])
            if swing and abs(s.angular_velocity.z) > .001 and s.velocity.x > .1:
                report.setdefault('blended', row)
            if not s.reached:
                return False
            assert math.dist(p.to_tuple(), report['target']) < .01 and abs(yaw-report['yaw']) < .01, row
            assert s.velocity.length() < .001 and s.angular_velocity.length() < .001 and len(s.planted_slots) == 4
            assert all(v.length() < .001 for v in s.hand_velocities)
            report['held'] = row
            return s.elapsed-report.setdefault('arrived', row)[1] >= .5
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
        test = report['case']
        if 'hunt' not in report:
            if body.actor_has_tag('StandComplete'):
                if test in ('cornerfield', 'switchfield'):
                    assert api.suppress_telekinesis(body, False)
                    handover(s, api.gait_motion(body))
                target.set_actor_location(origin+u.Vector(280., 0., 0.), False, True)
                navigator.call_method('RequestHunt', (body, target, 0., 3))
                assert navigator.get_editor_property('Pursuing') and navigator.get_editor_property('Active')
                report['hunt'] = now
            return False
        # Смена курса в начале переноса, пока есть время проверить второй шаг.
        assert s.suppressed == (test not in ('cornerfield', 'switchfield'))
        assert report.setdefault('fieldEnabled', not s.suppressed) == (not s.suppressed)
        yaw = body.get_actor_rotation().yaw
        report.setdefault('heading', []).append([now, yaw, s.angular_velocity.z])
        if ('changed' not in report and s.velocity.length() > .1 and (test != 'cornerlate' or p.x > 41.) and (
                (not swing and p.x > 28.) if test == 'switchload' else bool(swing))):
            report['changed'] = row
            serial = body.get_editor_property('GaitCommandSerial')
            if switching:
                goal = u.BeholderMotionGoal()
                goal.center = origin+u.Vector(62., 0., 400. if test == 'switchblocked' else 0.)
                goal.seconds, goal.jump, goal.orientation = 2., True, body.get_actor_rotation()
                report['accepted'] = api.request_gait_motion(body, [goal])
            else:
                x = -140. if test == 'cornerflip' else 280.
                y = -85. if test == 'cornermirror' else 85.
                if test in ('cornerhard', 'cornerslow'):
                    x, y = 52., 200.
                if test in ('cornercross', 'cornerlimit'):
                    # Один и тот же излом без предварительного доворота корпуса.
                    x, y = 20., 85.
                if test in ('cornerend', 'cornerendweak'):
                    # Последний шаг: не остаётся места для двух шагов с доворотом.
                    x, y = 97., 16.3
                if test in ('cornertight', 'cornertired'):
                    # Направление как в cornerfollow, но только два окна до цели.
                    x, y = 141.943, 33.531
                target.set_actor_location(origin+u.Vector(x, y, 0.), False, True)
                report['turnGoal'] = [x, y, 0.]
                if test == 'cornerdeny':
                    report['accepted'] = api.set_gait_facing(body, u.BeholderFacing.TURN_IN_PLACE, None)
                elif test == 'cornerlook':
                    report['accepted'] = api.set_gait_facing(body, u.BeholderFacing.COMBAT, target)
                elif steering and test not in ('cornercross', 'cornerlimit'):
                    report['accepted'] = api.set_gait_facing(body, u.BeholderFacing.TRAVEL, None)
                if test in ('cornerweak', 'cornerhard', 'cornerslow', 'cornerlimit', 'cornerendweak', 'cornertired'):
                    report['limit'] = 1200. if test in ('cornerslow', 'cornerlimit', 'cornerendweak', 'cornertired') else 1800.
                    u.SystemLibrary.execute_console_command(w, 'beholder.LegForceRate '+str(report['limit']))
            after = api.gait_motion(body)
            handover(s, after)
            assert list(s.support_forces) == list(after.support_forces)
            assert body.get_editor_property('GaitCommandSerial') == serial+int(switching and report['accepted'])
            report['next'] = str(after.method)
            return False
        if switching and 'changed' in report:
            if (test == 'switchbrake' and 'again' not in report and str(s.method) == 'Handoff' and
                    not swing and .05 < s.velocity.x < .8*report['changed'][3][0]):
                if 'braking' not in report:
                    report['braking'] = row
                elif s.velocity.x < report['braking'][3][0]:
                    assert redirect_jump(s, row, (54., 0., 0.), 'again')
            if report['accepted'] and not s.planted_slots:
                assert str(s.method) == 'Jump' and not s.contact_force.length()
                a = report.setdefault('air', row)
                assert (s.system_velocity-u.Vector(*a[4])+up*(980.*(s.elapsed-a[1]))).length() < .002, row
            elif 'air' in report and 'catch' not in report:
                assert len(s.planted_slots) == 4 and s.velocity.z < 0.
                assert all(s.hand_velocities[i].length() < .001 and s.support_forces[i].length() < .001
                           for i in s.planted_slots), row
                report['catch'] = row
            if not report['accepted']:
                if p.x > 56.:
                    report['continued'] = row
                    return True
            elif s.reached:
                if test == 'switchbrake':
                    assert report['again'][1] < report['air'][1]
                assert (p-u.Vector(54. if test == 'switchbrake' else 62., 0., 0.)).length() < .01 and not swing and len(row[8]) == 4
                assert s.velocity.length() < .001 and s.angular_velocity.length() < .001
                assert 'catch' in report and all(v.length() < .001 for v in s.hand_velocities)
                report['held'] = row
                return now-report.setdefault('atRest', now) >= .5
            assert now-report['hunt'] < 100., row
            return False
        if test == 'cornercommit' and 41. < p.x < 48. and swing and 'limit' not in report:
            # Первая касательная уже рассчитана. Смена dF/dt требует
            # проверить вход следующего шага с новым пределом.
            report['limit'] = 1200.
            report['lowered'] = row
            u.SystemLibrary.execute_console_command(w, 'beholder.LegForceRate 1200')
            handover(s, api.gait_motion(body))
        if test == 'cornerfixed' and abs(yaw) > 5. and 'fixed' not in report:
            assert api.set_gait_facing(body, u.BeholderFacing.FIXED, None)
            handover(s, api.gait_motion(body))
            report['fixed'] = row
        if test == 'cornerflip' and 'changed' in report and s.velocity.x < -.1:
            report['reversed'] = row
            return True
        distance = 38. if test in ('cornerfollow', 'cornermirror', 'cornerlate') else 18. if steering else 4.
        if test in ('cornerend', 'cornerendweak'):
            distance = 8.
        if test in ('cornertight', 'cornertired'):
            # Пройти и второй стык после отказа от длинного шага.
            distance = 30.
        if 'changed' in report and abs(p.y) > distance:
            assert not report['repeats']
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
            # Поворот на месте не прерывает перенос. Высота исключает
            # также передачу в прыжок через следующую посадку.
            bad.center, bad.seconds, bad.jump = body.get_actor_location()+u.Vector(80., 0., 400.), 1., True
            for _ in range(5):
                assert not api.set_gait_facing(body, u.BeholderFacing.TURN_IN_PLACE, None)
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
    if trail_cut:
        return trail_frame(w, s, row)
    if live_block:
        assert now < 150. and not body.actor_has_tag('StandComplete')
        if swing and p.x > 20. and len(row[8]) == 3 and s.velocity.length() > .01:
            # Искусственный запрет именно физического подшага, не удаление опоры.
            point, side = shaft_obstacle(w, row[8][0])
            block(w, point-side*11., side)
            before = s
            report['blocked'] = row
            u.SystemLibrary.execute_console_command(w, 'beholder.TestNoForecast 2')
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
    if case == 'road' and 'through' not in report and s.selected_goal == 1:
        assert abs(p.x-2000.) < .1 and abs(s.velocity.x-20.) < .05, row
        report['through'] = row
    if case == 'road' and s.selected_goal >= 2:
        assert 'through' in report and abs(p.x-2840.) < .1 and s.velocity.length() < .001, row
        assert s.suppressed and not report['repeats'] and not swing and row[8] == [0, 2, 4, 6]
        assert report['swings'] >= 20 and report['recoil'] > 10.
        report['finish'] = row
        if report['case'] == 'roadnormal':
            report['standBody'] = body.get_path_name()
            phase, mark = 'return_arena', now
            press(w, 'BackSpace')
            return False
        return True
    if report['case'] == 'roadvary':
        # Разные разрезы одного переноса перед проходной целью и на плитах.
        # Изменение длительности касается только мира изолированного PIE.
        assert s.suppressed and not report['repeats'], row
        if 1860. <= p.x < 2030. or 2240. <= p.x < 2650.:
            scale = (.091032, .825592, .54, .23, .98, .18, .7)[report['frames'] % 7]
            u.GameplayStatics.set_global_time_dilation(w, scale)
            report.setdefault('cuts', []).append([p.x, now, s.elapsed, swing, scale])
        elif 'cuts' in report:
            u.GameplayStatics.set_global_time_dilation(w, 1.)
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
            # Стенд снимает плитку по нагруженным кончикам. При касании
            # PlantedSlots уже содержит лапу 0, но сила ещё может быть нулевой.
            if 0 not in previous:
                assert not s.support_forces[0].length() and 'beforeLoss' not in report, row
                report.setdefault('upperTouch', row)
                return False
            assert 'beforeLoss' not in report and str(s.method) == 'Walk', row
            assert len(previous[0]) == 3 and s.support_forces[0].length() > 0.
            assert any(4300. < t.x < 4420. and t.y < 0. and t.z < -100.
                       for t in (tip-origin for tip in previous[0]))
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
        if report['case'] in ('bare', 'course', 'trailblock', 'trailblockfield'):
            if 9 <= s.selected_goal <= 12:
                # На входе с +X после прохождения цели разрешена дуга
                # разворота на +Y. На стене снова строго в плоскости ребра.
                preparing = s.selected_goal == 9 and p.y < 75. and body.get_actor_up_vector().z > .99999
                assert abs(p.x-5300.) < (24.05 if preparing else .05)
                block_pose(row, s, u.Vector(0., 1., 0.), 310.)
            if s.selected_goal == 13 and 'backTop' not in report:
                assert 'side' in report and 'below' in report and report['wallFrames'] > 0
                assert (p-u.Vector(5300., 0., 0.)).length() < .05 and body.get_actor_up_vector().z > .99999
                assert sorted(s.planted_slots) == [0, 2, 4, 6]
                report['backTop'] = row
            if s.selected_goal == 14 and report['case'].startswith('trailblock'):
                assert 'backTop' in report and abs(p.x-6100.) < .05 and not report['repeats']
                report['finish'] = row
                return True
        # После сложных опор возможен остаточный натяг. Для проверки
        # до и после первого отрыва нужны обе границы каждого интервала.
        if report['case'] == 'bare':
            record_loads = s.selected_goal in (13, 16, 21)
            if record_loads != report.get('recordLoads', False):
                level_name = 'VeryVerbose' if record_loads else 'Verbose'
                u.SystemLibrary.execute_console_command(w, 'Log LogTemp '+level_name)
                report['recordLoads'] = record_loads
        if case == 'course' and 21 <= s.selected_goal <= 24:
            trace = 2 if s.selected_goal == 21 and p.x < report.get('traceStart', p.x)+180 else 1
            if s.selected_goal == 21:
                report.setdefault('traceStart', p.x)
            if report.get('trace') != trace:
                u.SystemLibrary.execute_console_command(w, 'beholder.TraceStride '+str(trace))
                report['trace'] = trace
        report.setdefault('goals', {}).setdefault(str(s.selected_goal), [now, p.to_tuple()])
        wall = s.selected_goal == 24 and report['case'] in ('bare', 'walklane')
        if report['case'] == 'walkgrade' or wall:
            # В покое физические часы тоже идут. Отдельно ограничить
            # поиск из одной стойки на обходе стены и перед склоном.
            progress = report.get('advance')
            if not progress or math.dist(p.to_tuple(), progress[1]) > 1.:
                report['advance'] = [now, p.to_tuple()]
            else:
                assert now-progress[0] < 90., ('нет продвижения', progress, row)
        if wall:
            report.setdefault('detour', []).append([row, [v.to_tuple() for v in s.support_forces],
                [(m.get_world_location()-origin).to_tuple() for m in mounts],
                {k: [(v-origin).to_tuple() for v in tips] for k, tips in previous.items()}])
        if report['case'] == 'walklink' and s.selected_goal == 22:
            assert set(report['goals']) == {'20', '21', '22'} and not report['repeats']
            assert abs(p.x-9600.) < .1 and abs(s.velocity.x-20.) < .05
            report['finish'] = row
            return True
        if report['case'] == 'walklane' and s.selected_goal == 25:
            assert all(str(i) in report['goals'] for i in (22, 23, 24)) and not report['repeats']
            assert abs(p.x-13710.) < .1 and abs(s.velocity.x-20.) < .05
            report['laneExit'] = report['finish'] = row
            return True
        if report['case'] == 'walkgrade' and s.selected_goal == 26:
            assert set(report['goals']) == {'24', '25', '26'} and not report['repeats']
            assert abs(p.x-20600.) < .1 and abs(s.velocity.x-20.) < .05
            report['finish'] = row
            return True
        if report['case'] == 'courseshift' and s.selected_goal == 23:
            assert len(report['goals']) == 24 and not report['repeats'] and abs(s.velocity.x-20.) < .05
            report['shiftExit'] = row
            return True
        if p.x >= 20600. and s.selected_goal >= 26:
            assert body.actor_has_tag('StandDisturbed') and report['swings'] > 100
            assert all(str(i) in report['goals'] for i in range(26))
            assert abs(s.velocity.x-20.) < .05
            report['finish'] = row
            return True
    if body.actor_has_tag('StandComplete'):
        assert not full_course and case not in ('rimcut', 'hang', 'road', 'view', 'rate', 'stepcut')
        if plate:
            if report['case'] in ('edgecut', 'bareedgestop', 'edgeback'):
                assert 'disturbed' in report
            assert p.length() < .1 and row[8] == [0, 2, 4, 6] and not swing and row[9] != 'Swing'
            assert s.velocity.length() < .001 and s.angular_velocity.length() < .0001
            assert not report['repeats']
            assert any(x < -119.9 and abs(z+234.) < .1 and holds == [1, 3, 5, 7]
                       for _, _, x, z, _, _, holds, *_ in report['plate'])
            arrival = report.setdefault('arrival', row)
            assert now-arrival[0] < 5. and s.elapsed > old_elapsed and body.get_editor_property('StanceValid')
            assert all(v.length() < .001 for v in s.hand_velocities)
            assert api.drive_acceleration(body).length() < .01 and api.drive_moment(body).length() < .001
            if min(now-arrival[0], s.elapsed-arrival[1]) < .5:
                return False
            report['rest'] = row
        if case in ('loss', 'trip', 'split', 'drop', 'shove'):
            assert 'loss' in report and len(s.planted_slots) == 4
            if forced:
                assert 'live' in report and 'resume' in report and not report['repeats']
                assert p.x >= 239.9 and abs(p.z+32.) < .01 and s.velocity.length() < .001
        if case in ('walk', 'steps', 'field'):
            assert report['swings'] and report['recoil'] > 1.
        if report['case'] in walk_targets:
            assert s.suppressed and not report['repeats'] and not swing
            assert row[8] == [0, 2, 4, 6] and s.velocity.length() < .001
            assert (p-u.Vector(*report['target'])).length() < .1, row
            if report['case'] == 'duck':
                assert min(r[2][2] for r in report['rows'] if 340. < r[2][0] < 540.) < -40.
            if report['case'] == 'ledge55':
                assert max(r[2][2] for r in report['rows'] if 140. < r[2][0] < 340.) > 40.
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
            series = set((home/'Saved').glob('GaitFrames-*.csv'))-previous_series
            if len(series) == 1:
                report['series'] = series.pop().rename(home/(tag+'.csv')).name
            elif series:
                report['error'] = f'Несколько миров в серии: {series}'
            report.update(passed='error' not in report, finalPIE=False)
            (home/(tag+'.json')).write_text(json.dumps(report, default=str))
            # В серии каждый сценарий создаёт собственный PIE, наблюдатель
            # и CSV. Следующий мир разрешён только после выгрузки текущего.
            if 'on_isolated_complete' in globals():
                on_isolated_complete(tag)
            else:
                u.EditorPythonScripting.set_keep_python_script_alive(False)
            return
        assert time.monotonic() < deadline, phase
        if phase == 'boot':
            u.SystemLibrary.execute_console_command(editor.get_editor_world(), 'beholder.FrameReportMs 100')
            u.SystemLibrary.execute_console_command(editor.get_editor_world(), 'beholder.FrameSeries 1')
            detail = 'Display' if 'quietrealview' in report['case'] else 'Verbose'
            u.SystemLibrary.execute_console_command(editor.get_editor_world(), 'Log LogTemp '+detail)
            phase = 'arena'
            level.editor_request_begin_play()
            return
        if not world or not u.GameplayStatics.get_game_state(world):
            assert phase == 'arena'
            return
        now = u.GameplayStatics.get_time_seconds(world)
        if now == last or now < .35:
            return
        if phase == 'run' and (realtime or plate or detour or moving_clock or reach_from_hook or
                               report['case'] in ('vine', 'gap', 'vinefield', 'gapfield')):
            report.setdefault('frameTimes', []).append([now, time.monotonic(), now-last])
        if (vary or moving_clock or report['case'] in ('gapvary', 'gaprest', 'edgevary', 'bareedgevary',
                                                       'blockvary', 'blockvaryfield')) and phase == 'run':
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
        assert now < (12000. if full_course else 4500. if case in ('walk', 'field', 'road') else
                      110. if case == 'rimcut' else 2000. if corner_block else 1200.), phase
        if not observe(world, now):
            return
    except Exception:
        report.update(error=traceback.format_exc(), failedPhase=phase)
    phase = 'end'
    if level.is_in_play_in_editor():
        level.editor_request_end_play()


u.EditorPythonScripting.set_keep_python_script_alive(True)
handle = u.register_slate_post_tick_callback(tick)
