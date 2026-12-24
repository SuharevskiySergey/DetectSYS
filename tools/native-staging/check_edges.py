"""Isolated StrideParity PIE: edge transfers, support sets and return journey.

Use trace_motion to record the published poses, require_stroke for the
continuous-transfer checks at 20 Hz or higher, and expected_pace for the
requested gait (0 selects the obstacle's automatic mode).
"""
import json
import itertools
import math
from pathlib import Path
import time
import traceback

import unreal as u

home = Path(__file__).parent
assert (home/'StrideParity.uproject').is_file()
level = u.get_editor_subsystem(u.LevelEditorSubsystem)
editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
assert not level.is_in_play_in_editor() and not editor.get_game_world()
report = dict(runs=[], samples=[])
phase = 'boot'
deadline = time.monotonic()+300
walking_steps = {14, 15, 18, 27}
# Thickness and world X of the free edge. Case 32 moves the lip as well.
sheets = {13: (24, 3155), 16: (36, 3155), 32: (30, 3170)}
continuous_cases = walking_steps | sheets.keys() | {12, 19, 26}


def check_pairs(row):
    frames = row['motion']
    pairs = []
    start = 0
    previous = set()
    for swing, group in itertools.groupby(frames, lambda f: f[7]):
        flight = list(group)
        end = start+len(flight)
        if swing:
            assert len(swing) <= 2 and not previous.intersection(swing)
            previous = set(swing)
        if len(swing) == 2:
            assert start and end < len(frames) and not frames[start-1][7] and not frames[end][7]
            held = set(flight[0][8])
            assert len(held) == 4 or (row['n'] in sheets and len(held) == 2)
            assert len(previous) == 2 and not held & previous
            assert all(held == set(f[8]) for f in flight)
            before, after = set(frames[start-1][8]), set(frames[end][8])
            assert before in (held, held | previous) and after in (held, held | previous)
            assert (before | after) == held | previous
            kind = 'attach' if before == held else 'release' if after == held else 'replant'
            trip = [max(math.dist(flight[0][12][i], f[12][i]) for f in flight) for i in range(2)]
            assert min(trip) > 1., trip
            travel = sum(math.dist(a[1:4], b[1:4]) for a,b in zip(flight,flight[1:]))
            assert travel > .05, (kind, swing, travel)
            pairs.append(dict(kind=kind, slots=sorted(swing), held=sorted(held), wrists=trip,
                              travel=travel))
        start = end
    row['pairs'] = pairs
    if row['n'] in sheets:
        assert [p['kind'] for p in pairs] == ['release','attach']*4, pairs
        assert [p['slots'] for p in pairs] == [[0,2], [5,7], [4,6], [1,3],
                                                [1,3], [4,6], [5,7], [0,2]]
        assert [p['held'] for p in pairs] == [[4,6]]*2+[[5,7]]*4+[[4,6]]*2
    elif row['n'] in (12, 19, 26):
        assert [p['kind'] for p in pairs] == ['attach', 'release']*(4 if row['n'] == 19 else 2), pairs
        if row['n'] != 19:
            front, rear = ([1,5], [2,6]) if row['n'] == 26 else ([5,7], [0,2])
            assert [p['slots'] for p in pairs] == [front, rear, rear, front]
    elif row['n'] in walking_steps:
        assert not pairs


def check_sheet_arc(row):
    """Measure both strokes independently of the planner's contact clock."""
    frames = row['motion']
    thickness, lip = sheets[row['n']]
    mid = 2495.-thickness*.5
    measured = []
    for name, sign, leg in [('out', 1, frames[:row['arriveBelow']]),
                            ('back', -1, frames[row['leaveBelow']:])]:
        angle = 0.
        roll = []
        for f in leg:
            raw = sign*math.degrees(math.atan2(f[4], f[6]))
            angle += math.remainder(raw-angle, 360.)
            if .01 < angle < 359.99:
                roll.append((f[0], angle, f[1], sign*(f[3]-mid)))
        assert roll and roll[0][1] < 1. and roll[-1][1] > 359.
        # Fit the horizontal offset from the outermost sample. Both the
        # entry and exit must follow the same circle up to the tangent.
        # The final braking ramp finishes at walking height, so fit the
        # radius at takeoff, not at the end of the roll.
        radius = sign*(row[name+'Launch'][3]-mid)
        outer = max(p[2] for p in roll)
        origin = outer-radius
        assert 75. < radius < 120.
        measured.append((radius,origin))
        assert lip+50. < outer < lip+radius and origin < lip
        takeoff = row[name+'Launch'][0]
        glide = [p for p in roll if takeoff <= p[0] <= row[name+'Brake'][0]]
        errors = [abs(math.hypot(max(x-origin, 0.), z)-radius) for t,a,x,z in glide]
        assert max(errors) < .1, (name, max(errors))
        assert all(b[3] <= a[3]+.001 for a,b in zip(glide, glide[1:]))
        assert glide[0][2] < origin and glide[0][3] > roll[0][3]+2.
        assert row[name+'Thrust'] > 0. and row[name+'PeakTorque'] > 0.
        assert row[name+'RearMoment'] > 0. and row[name+'LineError'] < .01
        assert 43. < row[name+'Launch'][1] < 48.
        assert 179. < row[name+'Reach'][1] < 184. and abs(row[name+'Reach'][3]-mid) < thickness*.5
        assert 245. < row[name+'Catch'][1] < 250. and row[name+'Catch'][2] > lip
        assert 253. < row[name+'Release'][1] < 259.
        assert 340. < row[name+'Brake'][1] < 350.
        # Compare pitch at fixed *positions* around the measured rim. The
        # camera moves with the creature, so a frame number or time is not
        # a reliable reference for how far the sockets lead the centre.
        stations = [(math.degrees(math.atan2(x-origin, z)), a) for t,a,x,z in glide]
        lead = {}
        departure = 4.4 if sign == 1 else 9.3
        for station, lower, upper in [(departure,65,75), (54,118,122), (90,178,182), (109,220,240),
                                      (129,245,255), (154,270,280)]:
            (s0, a0), (s1, a1) = next((a,b) for a,b in zip(stations,stations[1:])
                                      if a[0] <= station < b[0])
            pitch = a0+(a1-a0)*(station-s0)/(s1-s0)
            assert lower <= pitch <= upper, (name, station, pitch)
            lead[station] = pitch
        row[name+'Pitch'] = lead
        assert math.dist(roll[-1][2:],(3000.,-105.-thickness*.5)) < 1.
        # During the free swing there is no second angular impulse.
        # Check the observed pitch against the line joining the two events.
        t0, a0 = row[name+'Launch'][:2]
        t1, a1 = row[name+'Brake'][:2]
        rate = (a1-a0)/(t1-t0)
        coast_error = max(abs(a-a0-rate*(t-t0)) for t,a,x,z in glide if t <= t1)
        assert rate > 0. and coast_error < 3., (rate, coast_error)
        assert roll[-1][2] < origin
        # Check the exchange itself, which the quarter-turn windows
        # deliberately omit. Measure the cruise in six 20 Hz frames so
        # a single discrete pose at a frame boundary cannot bias the rate.
        hand = row[name+'Exchange']
        assert min(hand) < 249. and max(hand) > 251.
        speeds, cruise = [], []
        j = 0
        for i,(t,a,x,z) in enumerate(roll):
            while j < len(roll) and roll[j][0]-t < .299:
                j += 1
            if j == len(roll):
                break
            end,b = roll[j][:2]
            speed = (b-a)/(end-t)
            if a > 1. and b < 359.:
                speeds.append(speed)
            if 225. < a < b < 315.:
                cruise.append(speed)
        assert min(speeds) > .5 and max(cruise)/min(cruise) < 1.35, (min(speeds), min(cruise), max(cruise))
        row[name+'Arc'] = dict(radius=radius, overhang=outer-lip, error=max(errors),
                               minSpeed=min(speeds), peakSpeed=max(speeds),
                               cruise=[min(cruise),max(cruise)], exchange=[min(hand),max(hand)],
                               coast=rate, coastError=coast_error)
    assert math.dist(*measured) < .1, measured


def check_stroke(row):
    """Use world-space samples, not the planner's requested speed or duration."""
    frames = row['motion']
    travel, turn_samples = [], []
    stop = longest = stalled_turn = longest_turn = 0.
    sheet = row['n'] in sheets
    step = row['n'] in walking_steps
    if sheet:
        check_sheet_arc(row)
        # The straight ceiling orders are timed separately from the two
        # edge strokes. Include the actual stationary frames within each.
        frames = frames[:row['arriveBelow']]+frames[row['leaveBelow']:]
    for a, b in zip(frames, frames[1:]):
        distance = math.dist(a[1:4], b[1:4])
        if b[7] and b[7] != a[7]:
            travel.append(0.)
        elif b[7]:
            travel[-1] += distance
        stop = stop + b[0]-a[0] if (a[7] or b[7]) and distance < .001 else 0.
        longest = max(longest, stop)
        if not step:
            angle = math.degrees(math.atan2(b[4], b[6])) % 360
            if sheet or row['n'] == 19:
                # Check both moving quarters. Only the deep block uses
                # a stance on the end cap.
                angle %= 180
            if 10. < angle < 170.:
                # A window is more robust to discrete pose publication
                # than the velocity estimated from just two frames.
                turn_samples.append((b[0], angle))
                stalled_turn = stalled_turn + b[0]-a[0] if math.dist(a[4:7], b[4:7]) < 1.e-6 else 0.
                longest_turn = max(longest_turn, stalled_turn)
            else:
                stalled_turn = 0.
    row.update(swingTravel=sum(travel), longestHold=longest, swingCount=len(travel),
               movingSwings=sum(t > 1. for t in travel))
    # After walking under the sheet, a rear pair already within reach
    # of the lip can stay planted at the start of the return stroke.
    expected = 24 if step else 22 if sheet else 36 if row['n'] == 19 else 16
    # Count limbs separately from simultaneous beats.
    check_pairs(row)
    row['limbs'] = len(travel)+len(row['pairs'])
    assert row['limbs'] == expected and min(travel) > 1. and longest < .16, (travel, longest)
    # Ignore the stance between the two commands, but include all
    # four-foot intervals between swings within either command.
    far = row['arriveBelow'] if sheet else (max if step else min)(range(len(frames)), key=lambda i: frames[i][3])
    hold = 0.
    for leg in (frames[:far], frames[far:]):
        moving = [i for i, frame in enumerate(leg) if frame[7]]
        assert moving
        idle = 0.
        for i in range(moving[0], moving[-1]):
            a, b = leg[i:i+2]
            idle = idle + b[0]-a[0] if math.dist(a[1:4], b[1:4]) < .001 else 0.
            hold = max(hold, idle)
    row['interiorHold'] = hold
    assert hold < .16, hold
    if 'expected_pace' in globals():
        mode = expected_pace or (2 if sheet else 3)
        assert {b[11] for b in frames if b[7]} == {mode}
    if step:
        # Small changes in height during compression are intentional.
        # There must be no backtracking along the line of travel.
        assert all(a[1] <= b[1]+.001 for a,b in zip(frames[:far], frames[1:far+1]))
        assert all(a[1]+.001 >= b[1] for a,b in zip(frames[far:], frames[far+1:]))
        catch = next(b for b in frames if b[10]-b[9] > 70)
        rise = catch[10]-catch[9]
        row['firstLift'] = catch[3]-frames[0][3]
        assert 0. < row['firstLift'] < .55*rise, row['firstLift']
        row['compression'] = frames[-1][3]-min(b[3] for b in frames[far:])
        assert min(b[3] for b in frames[:far]) < frames[0][3]-2.
        assert row['compression'] > 2.
    else:
        # The old 90-degree sections stopped at their shared endpoints.
        windows = []
        for i, (t, angle) in enumerate(turn_samples):
            for j in range(i+1, len(turn_samples)):
                end, other = turn_samples[j]
                if end-t > .3:
                    break
                if end-t >= .19:
                    windows.append(abs(other-angle)/(end-t))
                    break
        assert windows and min(windows) > 5., min(windows, default=None)
        row['minTurnSpeed'] = min(windows)
        row['turnHold'] = longest_turn
        assert longest_turn < .1, longest_turn


def tick(dt):
    global phase, body, nav, since, run, number, demo, previous, last, anchor, tile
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
        now = u.GameplayStatics.get_time_seconds(w)
        tagged = u.GameplayStatics.get_all_actors_with_tag
        if phase == 'arena' and now < 6:
            return
        if phase in ('arena', 'next'):
            if not cases:
                report['passed'] = all(r['passed'] for r in report['runs'])
                u.SystemLibrary.execute_console_command(w, 'beholder.Stand 0')
                phase = 'exit'
                level.editor_request_end_play()
                return
            number = cases.pop(0)
            demo = {15: 14, 16: 13, 17: 12, 18: 14, 19: 12, 20: 14,
                    21: 14, 22: 14, 23: 13, 24: 14, 25: 12, 26: 12, 27: 14,
                    28: 12, 29: 12, 30: 14, 31: 12, 32: 13, 33: 13, 34: 13, 35: 13}.get(number, number)
            u.SystemLibrary.execute_console_command(w, 'beholder.Stand '+str(demo))
            since = now
            phase = 'load'
            return
        if phase == 'load':
            pair = tagged(w, 'BeholderStand')
            body, = [a for a in pair if 'Eight' in a.get_class().get_name()]
            nav, = [a for a in pair if a != body]
            previous = body.get_actor_location()
            if number in (25, 26):
                assert 'UEDPIE_' in body.get_path_name()
                if number == 25:
                    body.set_editor_property('MaxStepAngle', 90.)
                else:
                    body.set_actor_rotation(u.Rotator(yaw=90.), False)
            if number in (20, 21, 22, 23, 24, 27, 28, 29, 31, 33, 35):
                # Repurpose this stand's non-colliding studio backdrop in
                # PIE only, either as a removable hold or an obstruction.
                tile, = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.StaticMeshActor)
                         if (a.get_actor_location()-u.Vector(3060, -4630 if demo in (12,13) else -3770, 2600)).length() < .01]
                assert tile.get_world() == w and 'UEDPIE_' in tile.get_path_name()
                size, at = {20: ((90, 95, 10), (2895, -4305, 2491)),
                            21: ((10, 10, 10), (3155, -4200, 2677)),
                            22: ((10, 10, 4), (3215, -4253, 2598.2)),
                             # Obstruct the first or second receiving row.
                             23: ((56, 56, 4), (3134, -4265, 2471)),
                            24: ((10, 10, 4), (3215, -4253, 2598.2)),
                            # First rear stance during the unassisted pull.
                            27: ((50, 50, 10), (2983, -4278, 2490.2)),
                            # Cover only the second hook's landing, 2 mm proud of the wall.
                            28: ((4, 72, 72), (3153.2, -4124, 2427)),
                            29: ((4, 72, 72), (3153.2, -4124, 2427)),
                            # Slot 2 will be the partner, not the leader, on withdrawal.
                             31: ((90, 95, 10), (2895, -4095, 2491)),
                             # Cover the second row's receiving patch and
                             # nearby alternatives, clear of the first hooks.
                             33: ((56, 56, 4), (2960, -4305, 2471)),
                             35: ((40, 60, 4), (3134, -4265, 2472.8))}[number]
                if number in (22, 24, 27, 28, 31, 35):
                    tile.static_mesh_component.set_editor_property('component_tags',
                        ['BeholderPierce=12' if number == 35 else 'BeholderPierce=3'])
                elif number == 29:
                    tile.static_mesh_component.set_editor_property('component_tags', [])
                tile.set_actor_scale3d(u.Vector(*size)/100.)
                tile.set_actor_location(u.Vector(*at), False, False)
                tile.static_mesh_component.set_collision_profile_name('BlockAll')
            if number in (20, 22, 24, 30):
                # Block the low weight shift, leaving the steeper assisted
                # ascent open. These fixtures need actual hooks to break.
                mark = next(a for a in u.GameplayStatics.get_all_actors_of_class(w, u.StaticMeshActor)
                            if a.get_actor_location() == previous+u.Vector(0,424,0))
                assert 'UEDPIE_' in mark.get_path_name() and mark.get_world() == w
                mark.set_actor_scale3d(u.Vector(.05,.05,.05))
                mark.set_actor_location(u.Vector(3040,-4200,2554), False, False)
                mark.static_mesh_component.set_collision_profile_name('BlockAll')
                mark.set_actor_enable_collision(True)
            if number == 18:
                goal, = tagged(w, 'BeholderEdge')
                goal.set_editor_property('tags', ['BeholderAutoSurface'])
            if number == 19:
                goal, = tagged(w, 'BeholderEdge')
                goal.set_actor_location_and_rotation(previous-u.Vector(0, 0, 550),
                                                     u.Rotator(pitch=180), False, False)
            if number in (15, 16, 17, 32, 34):
                assert now-since < .6
                goal, = tagged(w, 'BeholderEdge')
                props = u.GameplayStatics.get_all_actors_of_class(w, u.StaticMeshActor)
                # Only temporary stand components are eligible. Vary the
                # measured face offset independently of the demo defaults.
                upper = number == 15
                pos = u.Vector(3550, -4200, 2525) if upper else u.Vector(2705, -4200, 2325 if number == 17 else 2483)
                plate, = [a for a in props if (a.get_actor_location()-pos).length() < .01]
                assert plate.get_world() == w and 'UEDPIE_' in plate.get_path_name()
                if number == 17:
                    plate.static_mesh_component.set_editor_property('component_tags', [])
                elif number == 34:
                    # Four such hooks can carry the shell. Two cannot.
                    plate.static_mesh_component.set_editor_property('component_tags', ['BeholderPierce=0.55'])
                else:
                    if upper:
                        plate.set_actor_location(pos-u.Vector(0, 0, 30), False, False)
                        delta = 30
                    else:
                        thickness, lip = sheets[number]
                        delta = thickness-24
                        plate.set_actor_scale3d(u.Vector(9, 5.4, thickness/100.))
                        plate.set_actor_location(pos+u.Vector(lip-3155, 0, -delta/2.), False, False)
                    goal.set_actor_location(goal.get_actor_location()-u.Vector(0, 0, delta), False, False)
            anchor = {}
            last = None
            run = dict(n=number, passed=False, mixed=False, hands=[], far=False, maxDelta=0., slip=0.,
                       forceError=0., torqueError=0.)
            report['runs'].append(run)
            phase = 'walk'
        p = body.get_actor_location()
        up = body.get_actor_up_vector()
        run['maxDelta'] = max(run['maxDelta'], (p-previous).length())
        previous = p
        done, failed = (body.actor_has_tag(t) for t in ('StandComplete', 'StandFailed'))
        if nav.get_editor_property('Active') or done:
            ids, tips, normals, forces = u.BeholderGaitMathLibrary.claw_contacts(body)
            pivot = (number in sheets or number == 35) and len(ids) == 6
            assert (pivot or len(ids) >= 9) and body.get_editor_property('StanceValid'), (p, len(ids))
            load = u.Vector(0, 0, 1)+u.BeholderGaitMathLibrary.drive_acceleration(body)/980.
            center = body.get_editor_property('Shell').get_world_location()
            if globals().get('trace_motion', False) or globals().get('require_stroke', False):
                # Measure the published shell, including stationary frames and
                # the real intervals at touchdown, independently of the planner.
                swings = list(u.BeholderGaitMathLibrary.swing_slots(body))
                run.setdefault('motion', []).append([
                    round(now-since, 5), *center.to_tuple(), *up.to_tuple(), swings,
                    sorted(set(ids)), min(t.z for t in tips), max(t.z for t in tips),
                    nav.get_editor_property('ActivePace')])
                if len(swings) == 2:
                    lost = number == 31 and run.get('dropped') and not run.get('caught')
                    assert len(ids) == (6 if pivot else 9 if lost else 12) and not set(ids).intersection(swings)
                    wrists = [body.get_editor_property('Driver'+str(i)).get_editor_property('ChildActor')
                              .get_editor_property('Leg7ZLeg').get_editor_property('HeadMount')
                              .get_world_location().to_tuple() for i in swings]
                    run['motion'][-1].append(wrists)
            state = u.BeholderGaitMathLibrary.gait_motion(body)
            assert state.field_spent <= 5880.00001
            net = (state.field_force+state.contact_force)/4900.
            torque = (state.field_torque+state.contact_torque)/49.
            roots = {}
            for i in set(ids):
                leg = body.get_editor_property('Driver'+str(i)).get_editor_property('ChildActor').get_editor_property('Leg7ZLeg')
                frame = leg.get_editor_property('LegRoot').get_world_transform()
                roots[i] = frame.translation
                force = sum((f for k, f in zip(ids,forces) if k==i), u.Vector())
                assert (force*4900.-state.socket_forces[i]).length() < .001
                assert force.length()*4900. <= state.leg_limits[i]+.001 <= 4910.0011
                net += force
                torque += (roots[i]-center).cross(force)
                run['maxForceN'] = max(run.get('maxForceN',0.), force.length()*4900.)
                if number in sheets and len(ids)==12 and min(n.z for n in normals)<0<max(n.z for n in normals):
                    run['exchangeN'] = max(run.get('exchangeN',0.), force.length()*4900.)
                    if force.length() > 1.e-6:
                        # Отдельно измеряем цилиндр по реальным точкам в мире.
                        axis = force / force.length()
                        points = leg.get_editor_property('Points')
                        length = leg.get_editor_property('RuntimeMaxLength')*(len(points)-1)*frame.scale3d.x
                        arm = max((frame.transform_location(v)-roots[i]).cross(axis).length() for v in points)
                        assert force.length()*4900. <= 4910*max(0.,1.-arm/length)+.01
            run['maxFieldN'] = max(run.get('maxFieldN',0.), state.field_spent)
            assert (state.linear_impulse-state.velocity*5.).length() < .005
            assert (state.angular_impulse-state.angular_velocity*50.).length() < .005
            run['forceError'] = max(run['forceError'], (net-load).length())
            demand = u.BeholderGaitMathLibrary.drive_moment(body)
            run['torqueError'] = max(run['torqueError'], (torque-demand).length())
            now_at = {}
            for i, pos in zip(ids, tips):
                key = i, sum(1 for k in now_at if k[0] == i)
                if key in anchor:
                    run['slip'] = max(run['slip'], (anchor[key]-pos).length())
                now_at[key] = pos
                if i % 2 and i not in run['hands']:
                    run['hands'].append(i)
            anchor = now_at
            if number in sheets:
                thickness, lip = sheets[number]
                top = {k for k,n in zip(ids,normals) if n.z > .999}
                bottom = {k for k,n in zip(ids,normals) if n.z < -.999}
                assert not top & bottom and top | bottom == set(ids)
                back = 'leaveBelow' in run
                walking = run['far'] and not back
                raw = math.degrees(math.atan2(up.x, up.z))
                previous_angle = run.get('angle', 0.)
                # A tangent stride can lean temporarily toward a moving
                # socket. Its lean is not another part of the edge roll.
                if walking:
                    assert up.z > .99 and body.get_actor_forward_vector().x > .99
                    angle = 360.
                else:
                    angle = previous_angle+math.remainder(raw-previous_angle, 360.)
                    assert abs(up.y) < .001
                progress = 360.-angle if back else angle
                direction = 'back' if back else 'out'
                assert -.01 <= angle <= 360.01, (angle, p)
                assert (angle-previous_angle)*(-1 if back else 1) >= -.001
                run['angle'] = angle
                near, far = (bottom, top) if back else (top, bottom)
                lead, hooks, deep = ({5,7}, {4,6}, {0,2}) if back else ({4,6}, {5,7}, {1,3})
                if top == {0,2,4,6} and not bottom and (done or 'entryAxes' not in run):
                    axes = []
                    for k in sorted(top):
                        driver = body.get_editor_property('Driver'+str(k)).get_editor_property('ChildActor')
                        mount = driver.get_editor_property('Leg7ZLeg').get_editor_property('HeadMount')
                        axes.append(mount.get_forward_vector().to_tuple())
                    if done:
                        run['twist'] = [math.degrees(2*math.asin(min(1., math.dist(a,b)*.5)))
                                        for a,b in zip(run['entryAxes'], axes)]
                        assert max(run['twist']) < .01, run['twist']
                    else:
                        run['entryAxes'] = axes
                rear = {1,3} if back else {0,2}
                moving = set(u.BeholderGaitMathLibrary.swing_slots(body))
                pose = [round(now-since, 5), progress, center.x, center.z]
                if pivot:
                    incoming = bool(near)
                    assert (near == lead and not far and 0. < progress < 246.) if incoming else (
                        not near and far == hooks and 254. < progress < 342.)
                    assert all(list(ids).count(i)==3 for i in (lead if incoming else hooks))
                    assert all(f.length() <= 3.20001 for f in forces)
                    assert not moving or moving in ((rear, hooks) if incoming else (lead, deep))
                    if moving == rear:
                        run.setdefault(direction+'Launch', pose)
                        # Side view at the first straightening. Measure the
                        # visible shafts, including both loaded legs, against
                        # their socket-to-wrist chords in the plane of travel.
                        if 68. <= progress <= 72. and direction+'Bow' not in run:
                            bows = {}
                            for slot in lead | rear:
                                driver = body.get_editor_property('Driver'+str(slot)).get_editor_property('ChildActor')
                                leg = driver.get_editor_property('Leg7ZLeg')
                                frame = leg.get_editor_property('LegRoot').get_world_transform()
                                points = [frame.transform_location(v) for v in leg.get_editor_property('Points')]
                                chord = points[-1]-points[0]
                                length = math.hypot(chord.x, chord.z)
                                assert length > 1.
                                bows[slot] = max(abs(chord.cross(v-points[0]).y)/length for v in points)
                            assert max(bows.values()) < 5., (pose, bows)
                            run[direction+'Bow'] = bows
                    if moving == hooks:
                        assert direction+'Launch' in run
                        run.setdefault(direction+'Reach', pose)
                    if moving == lead:
                        assert run[direction+'Handoff']
                        run.setdefault(direction+'Release',pose)
                    if moving == deep:
                        assert direction+'Release' in run
                        run.setdefault(direction+'Second',pose)
                elif 0.01 < progress < 90. and near == lead | rear and not far:
                    assert not moving and direction+'Launch' not in run
                    thrust = sum(f.z for k,f in zip(ids,forces) if k in rear)*(-1 if back else 1)
                    run[direction+'Thrust'] = max(thrust,run.get(direction+'Thrust',0.))
                    run[direction+'PeakTorque'] = max(demand.y*(-1 if back else 1),run.get(direction+'PeakTorque',0.))
                    moment = 0.
                    for slot in rear:
                        port = roots[slot]
                        force = sum((f for k,f in zip(ids,forces) if k==slot), u.Vector())
                        moment += (port-center).cross(force).y*(-1 if back else 1)
                        target = center+u.Vector(0,0,-35 if back else 35)
                        error = (target-port).cross(force).length()/force.length()
                        run[direction+'LineError'] = max(error,run.get(direction+'LineError',0.))
                    run[direction+'RearMoment'] = max(moment,run.get(direction+'RearMoment',0.))
                if near == lead and far == hooks:
                    assert direction+'Reach' in run
                    run.setdefault(direction+'Catch',pose)
                    if not back:
                        run.setdefault('hookX', p.x)
                    assert len(ids) == 12 and not moving and 245.99 <= progress <= 256.01
                    run.setdefault(direction+'Exchange', []).append(progress)
                    weakest = min(sum(f.length() for i,f in zip(ids,forces) if i == k) for k in near | far)
                    assert weakest > .01, (direction, weakest)
                    run[direction+'MinGrip'] = min(weakest, run.get(direction+'MinGrip', weakest))
                    run[direction+'Handoff'] = True
                if not near and far == hooks | deep and direction+'Second' in run:
                    run.setdefault(direction+'Brake',pose)
                if .01 < progress < 359.99:
                    half = progress > 180.
                    if not pivot:
                        assert not moving and len(ids)==12
                        if not near:
                            assert far == hooks | deep and direction+'Brake' in run
                        elif not far:
                            assert near == lead | rear and progress < 45.
                    counter = 'backSamples' if back else 'turnSamples'
                    run[counter] = run.get(counter, 0)+1
                    target = 270 if half else 90
                    mark = direction+str(target)
                    quarters = run.setdefault('quarters', {})
                    if abs(progress-target) < min(8., abs(quarters.get(mark, 0.)-target)):
                        assert body.get_actor_forward_vector().z * (-1 if back else 1) * (1 if half else -1) > .99
                        assert pivot and (far == hooks if half else near == lead)
                        quarters[mark] = progress
                    for k in set(range(8))-set(ids)-moving:
                        leg = body.get_editor_property('Driver'+str(k)).get_editor_property('ChildActor').get_editor_property('Leg7ZLeg')
                        pts = leg.get_editor_property('Points')
                        assert len(pts)==41 and all(pt==u.Vector() for pt in pts)
                    for k in set(ids):
                        strength = sum(f.length() for i,f in zip(ids,forces) if i == k)
                        if strength <= .01:
                            # In the second half a row switches between
                            # pushing and pulling when the load line crosses
                            # the opposite pair. Check the lever arm there,
                            # together with all 12 tips, torque and mesh lock.
                            assert load.z > .7
                            if half:
                                assert len(far) == 4
                                opposite = hooks if k in deep else deep
                            else:
                                assert not far and near == lead | rear
                                opposite = lead if k in rear else rear
                            other = sum((t for i,t in zip(ids,tips) if i in opposite), u.Vector())/6.
                            projected = center.x+((other.z-center.z)*load.x-demand.y)/load.z
                            # A small thrust can still have a long arm:
                            # the rear pair starts farther from the pivot
                            # than either row on the receiving surface.
                            residual = sum((t-other).cross(f).y for t,f in zip(tips,forces))
                            assert abs((other.x-projected)*load.z-residual) < .001
                            if half:
                                assert abs(other.x-projected) < 1.5, (other.x, projected, k, strength)
                            else:
                                assert all(sum(f.length() for i,f in zip(ids,forces) if i==j) < .011
                                           for j in near-opposite)
                            run['neutral'] = run.get('neutral', 0)+1
                        leg = body.get_editor_property('Driver'+str(k)).get_editor_property('ChildActor').get_editor_property('Leg7ZLeg')
                        head = leg.get_editor_property('HeadModule').get_editor_property('ChildActor')
                        mesh = head.get_editor_property('HeadMesh')
                        bones = []
                        for bone in ('Circle_004', 'Circle_003', 'Circle_005'):
                            assert mesh.get_bone_index(bone) >= 0
                            bones.append(mesh.get_socket_location(bone).to_tuple())
                        # The first two hooks must not move even across the
                        # four-foot handoff between the two half turns.
                        key = direction + str(k)
                        initial = run.setdefault('holds', {}).setdefault(key, bones)
                        run['boneSlip'] = max(run.get('boneSlip', 0.), max(
                            (u.Vector(*a)-u.Vector(*b)).length() for a,b in zip(initial,bones)))
                    assert run['boneSlip'] < .01
                assert not (bottom & {0,2,4,6}) and not (top & {1,3,5,7})
                frame = len(run.get('motion', []))
                if not run['far'] and p.x < 3000.01 and p.z < 2400:
                    assert bottom == {1,3,5,7} and angle > 359.99 and not top
                    assert abs(p.z-(2600-210-thickness)) < .1
                    run.update(far=True, arriveBelow=frame, ceilingFeet=[])
                if walking:
                    assert not top and bottom <= {1,3,5,7}
                    for k in (0,2,4,6):
                        leg = body.get_editor_property('Driver'+str(k)).get_editor_property('ChildActor').get_editor_property('Leg7ZLeg')
                        pts = leg.get_editor_property('Points')
                        assert len(pts)==41 and all(pt==u.Vector() for pt in pts)
                    for k in u.BeholderGaitMathLibrary.swing_slots(body):
                        assert k in (1,3,5,7)
                        if k not in run['ceilingFeet']:
                            run['ceilingFeet'].append(k)
                    if p.x < 2880.11 and len(ids)==12:
                        run['left'] = True
                    if run.get('left') and p.x > 2999.89 and len(ids)==12:
                        assert set(run['ceilingFeet'])=={1,3,5,7}
                        run['leaveBelow'] = frame-1
                if done:
                    assert back and angle < .01 and top == {0,2,4,6} and not bottom
                    assert set(run['quarters']) == {'out90','out270','back90','back270'}
                    assert all(t.x < center.x if k in (0,2) else t.x > center.x for k,t in zip(ids,tips))
            if number in (12, 26):
                # Track physical roots through the half-turn. The original
                # leading face, including the two old floor feet, faces in.
                legs = [body.get_editor_property('Driver'+str(i)).get_editor_property('ChildActor')
                        .get_editor_property('Leg7ZLeg') for i in range(8)]
                offsets = [leg.get_editor_property('LegRoot').get_world_location()-center for leg in legs]
                basis = body.get_actor_forward_vector(), body.get_actor_right_vector(), up
                local = [[d.x*a.x+d.y*a.y+d.z*a.z for a in basis] for d in offsets]
                original = run.setdefault('roots', local)
                assert all(abs(a-b) < .001 for old,new in zip(original,local) for a,b in zip(old,new))
                wall = {i for i,n in zip(ids,normals) if n.x > .999}
                floor = {i for i,n in zip(ids,normals) if n.z > .999}
                front = {5,7} if number == 12 else {1,5}
                lead = {k-1 for k in front}
                rear = {0,2,4,6}-lead
                assert wall <= lead | front and floor <= {0,2,4,6} and wall | floor == set(ids)
                if not run['far']:
                    if front <= wall and len(ids) == 18 and len(floor) == 4:
                        assert p.x < 3155 and up.z > .999
                        for k in front:
                            assert sum(f.length() for i,f in zip(ids,forces) if i == k) > .01
                        run.setdefault('hookX', p.x)
                    if 'hookX' in run:
                        assert front <= wall
                        if up.z > -.999:
                            assert lead <= floor, (p, up, floor, wall)
                        if floor == lead and wall == front:
                            run['pivot'] = sorted(lead | front)
                        if up.z < .999:
                            assert not rear & floor and 'pivot' in run
                        if lead & wall:
                            assert up.z < -.999 and 'turned' in run
                        # Measure the animated meshes independently of the
                        # locked contact record during the whole rotation.
                        for k in sorted(lead | front):
                            if k in lead and k not in floor:
                                continue
                            head = legs[k].get_editor_property('HeadModule').get_editor_property('ChildActor')
                            mesh = head.get_editor_property('HeadMesh')
                            bones = []
                            for bone in ('Circle_004', 'Circle_003', 'Circle_005'):
                                assert mesh.get_bone_index(bone) >= 0
                                bones.append(mesh.get_socket_location(bone).to_tuple())
                            initial = run.setdefault('holds', {}).setdefault(k, bones)
                            run['boneSlip'] = max(run.get('boneSlip', 0.), max(
                                (u.Vector(*a)-u.Vector(*b)).length() for a,b in zip(initial,bones)))
                        assert up.z <= run.get('lastUp', 1.)+.00001
                        run['lastUp'] = up.z
                    elif wall:
                        assert len(floor) == 4
                    if p.x > 3155 or up.z < .999:
                        assert 'hookX' in run
                    if -.99 < up.z < .99:
                        assert up.x > 0. and abs(up.y) < .001
                        if .67 < up.z < .74:
                            assert all(offsets[k].z < -38. for k in lead)
                            run['clockwise'] = True
                        assert floor == lead and wall == front
                        for k in rear:
                            points = legs[k].get_editor_property('Points')
                            assert len(points) == 41 and all(pt == u.Vector() for pt in points)
                        run['turnSamples'] = run.get('turnSamples',0)+1
                    if up.z < -.999 and floor == lead and wall == front:
                        run['turned'] = True
                    if p.z < 2340.01 and up.z < -.999 and wall == lead | front:
                        assert len(ids) == 12 and run.get('turnSamples',0) > 1 and run['turned'] and run['clockwise']
                        assert run['boneSlip'] < .01, run['boneSlip']
                        assert all(sum(f.length() for i,f in zip(ids,forces) if i == k) > .01 for k in wall)
                        assert min(t.z for i,t in zip(ids,tips) if i in lead) > max(
                            t.z for i,t in zip(ids,tips) if i in front)
                        for k in rear | {k+1 for k in rear}:
                            points = legs[k].get_editor_property('Points')
                            assert len(points) == 41 and all(pt == u.Vector() for pt in points)
                        run['far'] = True
                elif -.99 < up.z < .99:
                    assert wall == lead and floor == rear and up.x > 0.
                    run['backSamples'] = run.get('backSamples',0)+1
                if done:
                    assert floor == {0,2,4,6} and len(ids) == 12
                    assert run.get('backSamples',0) > 1
                    # The next walk must start astride the centre, not
                    # hanging from four contacts on the lip side.
                    assert all(t.x < center.x if k in rear else t.x > center.x for k,t in zip(ids,tips))
            if number == 25 and up.x > .999 and set(ids) == {0,2,4,6} and all(n.x > .999 for n in normals):
                run['far'] = True
            if globals().get('render', False):
                pair = set(u.BeholderGaitMathLibrary.swing_slots(body))
                for name, condition in [('start', number == 12 and len(ids) == 12 and not wall),
                                        ('reachBoth', number == 12 and pair == {5,7} and 3080 < p.x < 3084),
                                        ('foldBoth', number == 12 and pair == {0,2} and 3091 < p.x < 3096),
                                        ('pushDown', number == 13 and not back and progress > 25. and not pivot),
                                        ('foldUnder', number == 13 and pair == {0,2} and not back and pivot and progress>69.),
                                        ('reachUnder', number == 13 and pair == {5,7} and not back and progress > 224.),
                                        ('pushUp', number == 13 and back and progress > 25. and not pivot),
                                        ('foldAbove', number == 13 and pair == {1,3} and back and pivot and progress>69.),
                                        ('reachAbove', number == 13 and pair == {4,6} and back and progress > 224.),
                                        ('gripAbove', number == 13 and 'backCatch' in run),
                                        ('grip', number == 12 and 'hookX' in run),
                                        ('corner', number == 12 and .65 < up.z < .75),
                                        ('rotate', number == 12 and abs(up.z) < .05),
                                        ('inverted', number == 12 and up.z < -.99999 and floor == lead),
                                        ('wall', number == 12 and run['far']),
                                        ('gripUnder', number == 13 and 'hookX' in run),
                                        ('underside', number == 13 and run['far']),
                                        ('gripAbove', number == 13 and 'backCatch' in run),
                                        ('returned', number == 13 and back and progress > 359.99),
                                        ('rim', number == 13 and not back and progress >= 120.),
                                        ('half', number == 13 and not back and progress >= 250.),
                                        ('level', number == 13 and not back and progress >= 180.),
                                        ('release', number == 13 and pair == {4,6} and not back and angle > 275.),
                                        ('second', number == 13 and not back and progress >= 310.),
                                        ('braking', number == 13 and not back and 'outBrake' in run),
                                        ('threeQuarter', number == 13 and abs(angle-270.) < 2.),
                                        ('turned', number == 13 and angle > 359.99),
                                        ('left', number == 13 and p.x < 2910),
                                        ('push', number == 14 and 3035 < p.x < 3050),
                                        ('stride', number == 14 and run['mixed'] and not run['far']),
                                        ('climb', number == 14 and 3100 < p.x < 3140),
                                        ('over', number == 14 and 3160 < p.x < 3180),
                                        ('summit', number == 14 and p.x > 3309),
                                        ('lower', number == 14 and run['far'] and 3125 < p.x < 3145),
                                        ('brake', number == 14 and run['far'] and p.z < 2597)]:
                    if condition and name not in report.setdefault('shots', []):
                        report['shots'].append(name)
                        if number == 12:
                            grips = {}
                            for leg_id in (2, 6, 7):
                                points = [t-center for i, t in zip(ids, tips) if i == leg_id]
                                if points:
                                    assert len(points) == 3
                                    grips[leg_id] = (sum(points, u.Vector()) / 3.).to_tuple()
                            report.setdefault('frames', {})[name] = dict(
                                center=center.to_tuple(), up=up.to_tuple(),
                                sockets=[d.to_tuple() for d in offsets], grips=grips,
                                floor=sorted(floor), wall=sorted(wall))
                        u.SystemLibrary.execute_console_command(w, 'Shot -nosuffix filename='+(home/(name+'.png')).as_posix())
            if number == 28 and not run.get('dropped') and set(u.BeholderGaitMathLibrary.swing_slots(body)) == {5,7}:
                assert set(ids) == {0,2,4,6}
                run['dropped'] = p.to_tuple()
                run['entry'] = [state.elapsed, state.velocity.to_tuple(), state.angular_velocity.to_tuple()]
                tile.set_actor_enable_collision(False)
            if number == 35 and not run.get('dropped') and set(u.BeholderGaitMathLibrary.swing_slots(body)) == {5,7}:
                assert pivot and set(ids) == {4,6} and up.z < -.99
                run['dropped'] = p.to_tuple()
                run['entry'] = [state.elapsed, state.velocity.to_tuple(), state.angular_velocity.to_tuple()]
                tile.set_actor_enable_collision(False)
            if number in (28,35) and run.get('dropped'):
                assert set(ids) == ({4,6} if number == 35 else {0,2,4,6})
                assert run['slip'] < .01 and state.field_spent <= 5880.00001
                run.setdefault('stop', []).append([state.elapsed, *p.to_tuple(), *state.velocity.to_tuple(),
                                                   *state.angular_velocity.to_tuple()])
            if number == 31:
                swing = set(u.BeholderGaitMathLibrary.swing_slots(body))
                if not run.get('dropped') and swing == {5,7}:
                    assert set(ids) == {0,2,4,6} and sum(i == 2 and abs(t.z-2496) < .01 for i,t in zip(ids,tips)) == 3
                    run['dropped'] = p.to_tuple()
                    tile.set_actor_enable_collision(False)
                elif run.get('dropped') and not run.get('caught'):
                    if swing:
                        assert swing == {5,7} and set(ids) == {0,4,6}
                        run['unloaded'] = True
                    else:
                        assert run.get('unloaded') and set(ids) == {0,4,5,6,7}
                        run['caught'] = True
                elif run.get('caught') and not run.get('withdrawn') and swing:
                    assert swing == {0,2} and set(ids) == {4,5,6,7}
                    run['withdrawn'] = True
                elif run.get('withdrawn') and not run.get('replanted') and (0 in ids or 2 in ids):
                    assert set(ids) == {0,2,4,5,6,7}
                    run['replanted'] = True
            if number == 20:
                if not run.get('dropped') and 5 in ids and 7 in u.BeholderGaitMathLibrary.swing_slots(body):
                    assert any(i == 0 and abs(t.z-2496) < .01 for i, t in zip(ids, tips))
                    tile.set_actor_enable_collision(False)
                    run['dropped'] = True
                elif run.get('dropped') and 0 not in ids and 7 not in ids:
                    run['caught'] = True
                if run.get('caught') and 0 in ids and 5 in ids and 7 in ids:
                    run['replanted'] = True
            if number in (22, 24):
                # The same upper hook breaks at two different stages:
                # during the second hook's swing or after the first pull.
                airborne = 7 if number == 22 else 4
                if not run.get('dropped') and 5 in ids and airborne in u.BeholderGaitMathLibrary.swing_slots(body):
                    held = [t for i, t in zip(ids, tips) if i == 5]
                    run['hook'] = [t.to_tuple() for t in held]
                    assert len(held) == 3 and sum(abs(t.z-2600.2) < .01 for t in held) == 1
                    tile.set_actor_enable_collision(False)
                    run['dropped'] = True
                elif run.get('dropped') and 5 not in ids and 7 in ids and p.z < 2675:
                    run['caught'] = True
                if run.get('caught') and p.z > 2704 and up.z > .999:
                    run['continued'] = True
            if number == 27:
                # Lose the low tripod as both front feet take the weight.
                # Verify that it actually unloads before gripping nearer the lip.
                if not run.get('dropped') and {k for k,t in zip(ids,tips) if t.z > 2599} == {4,6}:
                    low = [t for k,t in zip(ids,tips) if k == 0]
                    assert len(low) == 3 and all(abs(t.z-2495.2) < .01 for t in low)
                    run['dropped'] = p.to_tuple()
                    tile.set_actor_enable_collision(False)
                elif run.get('dropped') and not run.get('replanted'):
                    if 0 not in ids:
                        assert set(ids) == {2,4,6}
                        run['caught'] = True
                    elif run.get('caught'):
                        assert all(t.x > 3050 and abs(t.z-2495) < .01 for k,t in zip(ids,tips) if k == 0)
                        run['replanted'] = p.to_tuple()
            if number in walking_steps or number in (20, 22, 24, 30):
                high = 2570 if number == 15 else 2600
                assert all(n.z > .999 for n in normals)
                mixed = min(t.z for t in tips) < 2500 and max(t.z for t in tips) > high-1
                if number in walking_steps:
                    assert not run['hands'] and set(ids) <= {0,2,4,6}
                    assert all(i % 2 == 0 for i in u.BeholderGaitMathLibrary.swing_slots(body))
                    if mixed and not run['far'] and center.x < 3155:
                        # Measure support on the high bank before the shell
                        # crosses the lip, not just a wrist placed above it.
                        pull = sum(f.z for t,f in zip(tips,forces) if t.z > high-1)
                        run['pullWeight'] = max(run.get('pullWeight', 0.), pull)
                    if run['far'] and center.z < 2600:
                        run['brakeWeight'] = max(run.get('brakeWeight', 0.), net.z)
                    for i in (1,3,5,7):
                        leg = body.get_editor_property('Driver'+str(i)).get_editor_property('ChildActor').get_editor_property('Leg7ZLeg')
                        pts = leg.get_editor_property('Points')
                        assert len(pts) == 41 and all(pt == u.Vector() for pt in pts)
                    if mixed and len(ids) == 9:
                        key = 'descending' if run['far'] else 'ascending'
                        run[key] = run.get(key, 0)+1
                elif not run['far'] and p.z > 2601:
                    assert run['hands'] and run['mixed']
                run['mixed'] |= mixed
                run['far'] |= p.z > high+104.
            else:
                if number in sheets:
                    assert all(abs(n.z) > .999 for n in normals)
                run['mixed'] |= max(n.z for n in normals)-min(n.z for n in normals) > .99
                if number == 19 and up.z < -.999 and set(ids) == {4,5,6,7} and all(n.x > .999 for n in normals):
                    run['endCap'] = True
                if number == 19:
                    run['far'] |= up.z > .999 and p.z < 2050.01 and set(ids) == {1,3,5,7} and all(n.z < -.999 for n in normals)
                elif number not in sheets and number not in (12, 25, 26):
                    run['far'] |= up.z < -.999
            if last != list(ids):
                report['samples'].append([number, round(now-since, 3), *p.to_tuple(), up.z, list(ids)])
                last = list(ids)
        if done or failed or now-since > (440 if number == 19 else 240):
            run.update(end=p.to_tuple(), seconds=round(now-since, 2), failed=failed)
            supports = (not run['hands'] and run.get('ascending') and run.get('descending')
                        if number in walking_steps else run['hands'])
            run['passed'] = bool(done and run['far'] and run['mixed'] and supports
                                 and run['forceError'] < .00001 and run['torqueError'] < .001
                                 and run['slip'] < .01 and run['maxDelta'] < 55
                                 and (p-u.Vector(3000,-4200,2600)).length() < .1
                                 and up.z > .999 and len(ids) == 12)
            if number in (17, 21, 23, 29, 33, 34):
                run['passed'] = bool(failed and not run['hands'] and run['maxDelta'] < .001
                                     and body.get_editor_property('StanceValid')
                                     and len(u.BeholderGaitMathLibrary.claw_contacts(body)[0]) == 12)
            if number in (28, 35):
                # Пропала будущая опора. Тормозим, сохраняя импульс в
                # момент срыва, до полной остановки на старых кистях.
                final = u.BeholderGaitMathLibrary.gait_motion(body)
                t0, entry, spin = run['entry']
                duration = final.elapsed-t0
                stop = u.Vector(*run['dropped'])+u.Vector(*entry)*(.5*duration)
                run.update(stopSeconds=duration, stopCm=math.dist(run['dropped'],p.to_tuple()))
                run['passed'] = bool(failed and run.get('dropped') and not run['hands']
                                      and 0. < duration < 1. and run['stopCm'] > .001
                                      and (stop-p).length() < .002 and str(final.method) == 'Brake'
                                      and final.velocity.length() < .001 and final.angular_velocity.length() < .00001
                                      and final.reached and run['forceError'] < .00001 and run['torqueError'] < .001
                                      and body.get_editor_property('StanceValid')
                                      and set(u.BeholderGaitMathLibrary.claw_contacts(body)[0]) ==
                                      ({4,6} if number == 35 else {0,2,4,6}))
            if number == 30 and run['passed'] and 'motion' in run:
                check_pairs(run)
                assert {p['kind'] for p in run['pairs']} == {'attach','release','replant'}
            if number == 19:
                run['passed'] &= run.get('endCap', False)
            if number in (20, 27, 31):
                run['passed'] &= bool(run.get('replanted'))
            if number in (22, 24):
                run['passed'] &= run.get('continued', False)
            if run['passed'] and globals().get('require_stroke', False) and number in continuous_cases:
                check_stroke(run)
                if number in walking_steps:
                    assert run['pullWeight'] > .1 and run['brakeWeight'] > 1.
            phase = 'next'
    except Exception:
        report['error'] = traceback.format_exc()
        phase = 'exit'
        if level.is_in_play_in_editor():
            level.editor_request_end_play()


u.EditorPythonScripting.set_keep_python_script_alive(True)
handle = u.register_slate_post_tick_callback(tick)
