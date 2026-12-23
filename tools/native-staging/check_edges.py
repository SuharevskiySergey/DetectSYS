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
continuous_cases = walking_steps | {12, 13, 16, 19, 26}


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
            assert len(held) == 4 and len(previous) == 2 and not held & previous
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
    if row['n'] in (12, 13, 16, 19, 26):
        assert [p['kind'] for p in pairs] == ['attach', 'release']*(4 if row['n'] == 19 else 2), pairs
        if row['n'] != 19:
            front, rear = ([1,5], [2,6]) if row['n'] == 26 else ([5,7], [0,2])
            assert [p['slots'] for p in pairs] == [front, rear, rear, front]
    elif row['n'] in walking_steps:
        assert not pairs


def check_stroke(row):
    """Use world-space samples, not the planner's requested speed or duration."""
    frames = row['motion']
    travel, turn_samples = [], []
    stop = longest = stalled_turn = longest_turn = 0.
    turn = 270 if row['n'] in (13, 16) else 180
    step = row['n'] in walking_steps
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
            if row['n'] == 19:
                # Two half-turns, with an intermediate stance on the end cap.
                angle %= 180
            if 10. < angle < turn-10.:
                # A window is more robust to discrete pose publication
                # than the velocity estimated from just two frames.
                turn_samples.append((b[0], angle))
                stalled_turn = stalled_turn + b[0]-a[0] if math.dist(a[4:7], b[4:7]) < 1.e-6 else 0.
                longest_turn = max(longest_turn, stalled_turn)
            else:
                stalled_turn = 0.
    row.update(swingTravel=sum(travel), longestHold=longest, swingCount=len(travel),
               movingSwings=sum(t > 1. for t in travel))
    expected = 24 if step else 22 if turn == 270 else 36 if row['n'] == 19 else 16
    # Count limbs separately from simultaneous beats.
    check_pairs(row)
    row['limbs'] = len(travel)+len(row['pairs'])
    assert row['limbs'] == expected and min(travel) > 1. and longest < .16, (travel, longest)
    # Ignore the stance between the two commands, but include all
    # four-foot intervals between swings within either command.
    far = (max if step else min)(range(len(frames)), key=lambda i: frames[i][3])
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
        mode = expected_pace or (2 if turn == 270 else 3)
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
                    28: 12, 29: 12, 30: 14, 31: 12}.get(number, number)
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
            if number in (20, 21, 22, 23, 24, 27, 28, 29, 31):
                # Repurpose this stand's non-colliding studio backdrop in
                # PIE only, either as a removable hold or an obstruction.
                tile, = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.StaticMeshActor)
                         if (a.get_actor_location()-u.Vector(3060, -4630 if demo in (12,13) else -3770, 2600)).length() < .01]
                assert tile.get_world() == w and 'UEDPIE_' in tile.get_path_name()
                size, at = {20: ((90, 95, 10), (2895, -4305, 2491)),
                            21: ((10, 10, 10), (3155, -4200, 2677)),
                            22: ((10, 10, 4), (3215, -4253, 2598.2)),
                            # Midpoint of the first wrist's path past the
                            # 24 cm plate: 39 cm outside, 65 cm off centre.
                            23: ((5, 5, 5), (3194, -4265, 2483)),
                            24: ((10, 10, 4), (3215, -4253, 2598.2)),
                            # First rear stance during the unassisted pull.
                            27: ((50, 50, 10), (2983, -4278, 2490.2)),
                            # Cover only the second hook's landing, 2 mm proud of the wall.
                            28: ((4, 72, 72), (3153.2, -4124, 2427)),
                            29: ((4, 72, 72), (3153.2, -4124, 2427)),
                            # Slot 2 will be the partner, not the leader, on withdrawal.
                            31: ((90, 95, 10), (2895, -4095, 2491))}[number]
                if number in (22, 24, 27, 28, 31):
                    tile.static_mesh_component.set_editor_property('component_tags', ['BeholderPierce=3'])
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
            if number in (15, 16, 17):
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
                else:
                    if upper:
                        plate.set_actor_location(pos-u.Vector(0, 0, 30), False, False)
                    else:
                        plate.set_actor_scale3d(u.Vector(9, 5.4, .36))
                        plate.set_actor_location(pos-u.Vector(0, 0, 6), False, False)
                    goal.set_actor_location(goal.get_actor_location()-u.Vector(0, 0, 30 if upper else 12), False, False)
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
            assert len(ids) >= 9 and body.get_editor_property('StanceValid'), (p, len(ids))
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
                    assert len(ids) == (9 if lost else 12) and not set(ids).intersection(swings)
                    wrists = [body.get_editor_property('Driver'+str(i)).get_editor_property('ChildActor')
                              .get_editor_property('Leg7ZLeg').get_editor_property('HeadMount')
                              .get_world_location().to_tuple() for i in swings]
                    run['motion'][-1].append(wrists)
            net = u.Vector()
            torque = u.Vector()
            for pos, force in zip(tips, forces):
                net += force
                torque += (pos-center).cross(force)
            run['forceError'] = max(run['forceError'], (net-load).length())
            run['torqueError'] = max(run['torqueError'], torque.length())
            now_at = {}
            for i, pos in zip(ids, tips):
                key = i, sum(1 for k in now_at if k[0] == i)
                if key in anchor:
                    run['slip'] = max(run['slip'], (anchor[key]-pos).length())
                now_at[key] = pos
                if i % 2 and i not in run['hands']:
                    run['hands'].append(i)
            anchor = now_at
            if number in (13, 16):
                top = {k for k,n in zip(ids,normals) if n.z > .999}
                bottom = {k for k,n in zip(ids,normals) if n.z < -.999}
                assert not top & bottom and top | bottom == set(ids)
                angle = math.degrees(math.atan2(up.x, up.z))
                if angle < -1:
                    angle += 360
                assert -.01 <= angle <= 270.01
                if .01 < angle < 269.99:
                    assert abs(up.y) < .001 and len(ids) == 12
                    for k in set(ids):
                        assert sum(f.length() for i,f in zip(ids,forces) if i == k) > .01
                        leg = body.get_editor_property('Driver'+str(k)).get_editor_property('ChildActor').get_editor_property('Leg7ZLeg')
                        head = leg.get_editor_property('HeadModule').get_editor_property('ChildActor')
                        mesh = head.get_editor_property('HeadMesh')
                        bones = []
                        for bone in ('Circle_004', 'Circle_003', 'Circle_005'):
                            assert mesh.get_bone_index(bone) >= 0
                            bones.append(mesh.get_socket_location(bone).to_tuple())
                        key = ('return' if run['far'] else 'out') + str(k)
                        initial = run.setdefault('holds', {}).setdefault(key, bones)
                        run['boneSlip'] = max(run.get('boneSlip', 0.), max(
                            (u.Vector(*a)-u.Vector(*b)).length() for a,b in zip(initial,bones)))
                    assert run['boneSlip'] < .01
                if not run['far']:
                    assert angle >= run.get('angle', 0.)-.001
                    if top == {0,2,4,6} and bottom == {5,7}:
                        assert p.x < 3155 and angle < .01
                        run.setdefault('hookX', p.x)
                    if .01 < angle < 269.99:
                        assert 'hookX' in run and top == {4,6} and bottom == {5,7}
                        run['turnSamples'] = run.get('turnSamples', 0)+1
                        for k in (0,2):
                            leg = body.get_editor_property('Driver'+str(k)).get_editor_property('ChildActor').get_editor_property('Leg7ZLeg')
                            pts = leg.get_editor_property('Points')
                            assert len(pts)==41 and all(pt==u.Vector() for pt in pts)
                    if angle > 269.99 and top == {4,6} and bottom == {5,7}:
                        run['turned'] = True
                    if bottom & {4,6}:
                        assert run['turned'] and angle > 269.99
                    if bottom == {4,5,6,7} and p.x < 3000.01:
                        assert run['turnSamples'] > 2 and angle > 269.99
                        run['far'] = True
                else:
                    assert angle <= run['angle']+.001
                    if .01 < angle < 269.99:
                        assert top == {0,2} and bottom == {4,6}
                        run['backSamples'] = run.get('backSamples', 0)+1
                run['angle'] = angle
                if done:
                    assert run['backSamples'] > 2 and top == {0,2,4,6} and not bottom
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
                                        ('reachUnder', number == 13 and pair == {5,7} and 3123 < p.x < 3127),
                                        ('foldUnder', number == 13 and pair == {0,2} and 3130 < p.x < 3133),
                                        ('grip', number == 12 and 'hookX' in run),
                                        ('corner', number == 12 and .65 < up.z < .75),
                                        ('rotate', number == 12 and abs(up.z) < .05),
                                        ('inverted', number == 12 and up.z < -.99999 and floor == lead),
                                        ('wall', number == 12 and run['far']),
                                        ('gripUnder', number == 13 and 'hookX' in run),
                                        ('underside', number == 13 and run['far']),
                                        ('rim', number == 13 and up.x > .99),
                                        ('half', number == 13 and up.z < -.99),
                                        ('turned', number == 13 and run.get('turned')),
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
                tile.set_actor_enable_collision(False)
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
                if number in (13, 16):
                    assert all(abs(n.z) > .999 for n in normals)
                run['mixed'] |= max(n.z for n in normals)-min(n.z for n in normals) > .99
                if number == 19 and up.z < -.999 and set(ids) == {4,5,6,7} and all(n.x > .999 for n in normals):
                    run['endCap'] = True
                if number == 19:
                    run['far'] |= up.z > .999 and p.z < 2050.01 and set(ids) == {1,3,5,7} and all(n.z < -.999 for n in normals)
                elif number not in (12, 13, 16, 25, 26):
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
            if number in (17, 21, 23, 29):
                run['passed'] = bool(failed and not run['hands'] and run['maxDelta'] < .001
                                     and body.get_editor_property('StanceValid')
                                     and len(u.BeholderGaitMathLibrary.claw_contacts(body)[0]) == 12)
            if number == 28:
                run['passed'] = bool(failed and run.get('dropped') and not run['hands']
                                     and math.dist(p.to_tuple(), run['dropped']) < .001
                                     and body.get_editor_property('StanceValid')
                                     and set(u.BeholderGaitMathLibrary.claw_contacts(body)[0]) == {0,2,4,6})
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
