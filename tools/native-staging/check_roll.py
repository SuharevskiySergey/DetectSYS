"""StrideParity PIE, 20 Hz (slow: 3 Hz). Supply case and a unique tag."""
import json
import math
import time
import traceback
from pathlib import Path

import unreal as u

home = Path(__file__).parent
block_at = {'block': 170., 'block_up': 179., 'block_top': 201., 'block_down': 212.}
obstacle = case in block_at
assert (home/'StrideParity.uproject').exists() and case in (
    'roll', 'render', *block_at, 'slow', 'screen', 'mirror', 'straight', 'slip', 'invert')
level = u.get_editor_subsystem(u.LevelEditorSubsystem)
editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
assert not level.is_in_play_in_editor() and not editor.get_game_world()
until = time.monotonic()+320
phase = 'boot'
key = None
last_time = -1.
report = dict(case=case, rows=[], push=0, brake=0, coast=0, minEye=100., minToe=100., rotation=0.,
              minRollEye=100., minRollToe=100., maxSlip=0., minSeatedToe=100., minSeatedEye=100.,
              closing=0, opening=0, guarded=0, observers=[], detections=0,
              lateral=[0., 0.], heading=[0., 0.], maxSkid=0., maxOmega=0., strokes={},
              descent=0, braking=0, asymmetric=0, maxStep=0., fixedTipError=0.)
last_sites = {}
rendered = case in ('render', 'invert')
# The three bone-space landmarks and their closed HeadMount-space orbits
# give independent measurements of actual pose and commanded pose.
landmarks = (
    ('Circle_004', u.Vector(-.002413831426, 1.399659140579, 1.405110819841)),
    ('Circle_003', u.Vector(.000040803096, 1.402385046056, 1.402385046056)),
    ('Circle_005', u.Vector(-.000996946584, 1.405689223106, 1.399080617851)),
)
pivot = u.Vector(0., .000004025, 0.)
orbits = (
    (u.Vector(.054568918, .099432050, 76.581801432), u.Vector(.50179313371, -.86498765943, -2.5552354e-8)),
    (u.Vector(.001023552, .006716370, 76.581788043), u.Vector(-.99999992311, .00039215448, -2.0015829e-8)),
    (u.Vector(.023405356, .100352683, 76.581793833), u.Vector(.49931056189, .86642308532, 3.9200855e-8)),
)


def press(world, name):
    global key
    key = name
    u.SystemLibrary.execute_console_command(world, 'Input.+key '+name)


def check_sight(now, rotating):
    control = body.get_component_by_class(u.BeholderEyeControl)
    face, aperture = control.main_eye_face, control.main_eye_opening
    cone = control.is_antimagic_active()
    report['rows'][-1].extend([face, aperture, cone])
    if not rotating and not report['guarded']:
        if aperture == 1. and control.requested_opening == 1.:
            assert face == 3 and cone
            report['initialOpen'] = now
        elif 'initialOpen' in report:
            # BeginRoll disables the cone immediately; the first lid
            # movement occurs on the next component tick.
            assert not cone and control.requested_opening == 0.
            if aperture == 1.:
                report['closeCommand'] = now
            elif aperture > 0.:
                report['closing'] += 1
            else:
                report.setdefault('closed', now)
    if rotating:
        # The component can finish closing before the stand advances in
        # the same game tick. Require full closure even on that first tick.
        assert report['closing'] and face == 3 and aperture == 0. and not cone
        report.setdefault('closed', now)
        if not report['guarded']:
            assert not control.set_main_eye(4, 1.)
            control.set_antimagic(True, body.get_actor_location(), u.Vector(1, 0, 0))
            assert not control.is_antimagic_active()
            lids = body.get_components_by_class(u.BeholderMainLid)
            assert len(lids) == 6
            for lid in lids:
                assert lid.is_visible() and not lid.hidden_in_game and lid.is_mesh_section_visible(0)
                vertices = u.ProceduralMeshLibrary.get_section_from_procedural_mesh(lid, 0)[0]
                assert len(vertices) == 2721 and vertices[0].x > .996
            report['closedLids'] = len(lids)
        report['guarded'] += 1
        active = []
        for i in range(8):
            eye = control.read_eye(i)
            if eye.role != u.BeholderLimbRole.OBSERVE:
                continue
            assert not eye.extended and eye.axis.z > -.38 and not eye.shots
            assert not control.charge_beam(i, .5, .3)
            assert (eye.last_seen-eye.origin).length() > 1.
            if eye.visible:
                report['detections'] += 1
                if case == 'screen' and eye.target == cube:
                    report['screenSeen'] = eye.last_seen.to_tuple()
            active.append(i)
        assert active
        if hasattr(u, 'DetectSightComponent'):
            detector = body.get_component_by_class(u.DetectSightComponent)
            apertures = [detector.read_view(i).half_angle for i in range(8)]
            assert all(0. <= angle <= 45.*.85+.001 for angle in apertures)
            slots = [i for i, angle in enumerate(apertures) if angle > 0.]
            assert slots, (now, active)
            report['sightSlots'] = sorted(set(report.get('sightSlots', [])).union(slots))
        report['rows'][-1].append(active)
        report['observers'] = sorted(set(active).union(report['observers']))
    if not rotating and report['guarded'] and aperture > 0.:
        # The stopped body retains its actual yaw. Either side can win
        # with a screen in front; the inverted body's forward face is -X.
        assert now-report['closed'] >= 1.
        if obstacle:
            stopped = u.BeholderGaitMathLibrary.gait_motion(body)
            assert stopped.velocity.length() < .001 and stopped.angular_velocity.length() < .001
            assert face in (2, 3)  # После неполного оборота проём сбоку от преграды.
        else:
            assert face in ((2, 3) if case == 'screen' else (int(case == 'invert'),))
        assert cone == (aperture == 1.)
        report.setdefault('reopened', now)
        if aperture < 1.:
            report['opening'] += 1
        else:
            report['finalFace'] = face


def tick(dt):
    global phase, key, body, road, dummy, start, pc, original, view, camera, legs, claws, angle, cube, count, last_time
    try:
        w = editor.get_game_world()
        if phase == 'end':
            if w or level.is_in_play_in_editor():
                return
            report['finalPIE'] = False
            (home/(tag+'.json')).write_text(json.dumps(report, indent=2))
            u.unregister_slate_post_tick_callback(handle)
            u.EditorPythonScripting.set_keep_python_script_alive(False)
            return
        assert time.monotonic() < until
        if not w or not u.GameplayStatics.get_game_state(w):
            return
        # Slate can tick several times between two rendered game frames.
        now = u.GameplayStatics.get_time_seconds(w)
        if now == last_time:
            return
        last_time = now
        if key:
            u.SystemLibrary.execute_console_command(w, 'Input.-key '+key)
            key = None
        assert now < 600
        if now < 1:
            return
        if phase == 'boot':
            actors = {a.get_actor_label(): a for a in u.GameplayStatics.get_all_actors_of_class(w, u.Actor)}
            road = actors['Beholder_Gait_Demo']
            dummy = actors['CombatDummy_Manny'].get_component_by_class(u.BeholderCombatDummy)
            cube = actors['SM_Cube2']
            pc = u.GameplayStatics.get_player_controller(w, 0)
            view = pc.get_view_target()
            original = view.get_actor_location()
            start = road.get_actor_location()
            if case in ('mirror', 'straight'):
                u.SystemLibrary.execute_console_command(w, 'beholder.RollSteer '+('-1' if case == 'mirror' else '0'))
            if case == 'slip':
                u.SystemLibrary.execute_console_command(w, 'beholder.RollGrip 0.39')
            if case == 'invert':
                u.SystemLibrary.execute_console_command(w, 'beholder.RollInvert 1')
            press(w, 'R')
            phase = 'find'
            return
        assert not dummy.hits and (road.get_actor_location()-start).length() < .001
        if phase == 'find':
            stands = u.GameplayStatics.get_all_actors_with_tag(w, 'BeholderRollStand')
            if not stands:
                assert now < 6
                return
            body, = stands
            camera = pc.get_view_target()
            assert camera.get_class().get_name() == 'CameraActor'
            count, angle = 0, 0.
            phase = 'run'
        if phase == 'return':
            if u.GameplayStatics.get_all_actors_with_tag(w, 'BeholderStand'):
                return
            assert pc.get_view_target() == view and (view.get_actor_location()-original).length() < .01
            assert road.get_editor_property('StanceValid')
            report.update(passed=True, time=now)
            phase = 'end'
            level.editor_request_end_play()
            return
        count += 1
        if count in (4, 9):
            press(w, 'C')
        if count == 8:
            assert pc.get_view_target() == view
        if count == 13:
            assert pc.get_view_target() == camera
        loc = body.get_actor_location()
        x, h = loc.x-3000., loc.z-2495.
        up = body.get_actor_up_vector()
        a = math.atan2(up.x, up.z)
        delta = math.remainder(a-angle, 2*math.pi)
        angle = a
        report['rotation'] += math.degrees(delta)
        ids, tips, normals, forces = u.BeholderGaitMathLibrary.claw_contacts(body)
        _, _, _, _, cur = u.BeholderGaitMathLibrary.surface_contacts(body)
        report['rows'].append([now, x, h, report['rotation'], cur, sorted(set(ids))])
        if body.actor_has_tag('StandFailed') and not obstacle:
            raise AssertionError(('stand refused', now, cur, x))
        state = u.BeholderGaitMathLibrary.roll_motion(body)
        v, omega, skid, pushes = state[-4:] if state else (u.Vector(), u.Vector(), 0., 0)
        speed = v.length()
        rotating = omega.length() > 1.e-7
        motion = u.BeholderGaitMathLibrary.gait_motion(body)
        if obstacle and 'injected' in report:
            # При передаче управления тормозному манёвру RollMotion уже
            # пуст, а фактические скорости продолжаются в GaitMotion.
            assert str(motion.method) != 'Blocked' and now-report['at'] < 5.
            assert x+50. < report['wall']
            prev = report['runout'][-1]
            step = motion.elapsed-prev[0]
            assert step >= -1.e-8
            if abs(step) < 1.e-8:
                assert math.dist(prev[1], loc.to_tuple()) < .001
                assert math.dist(prev[2], motion.velocity.to_tuple()) < .001
                assert math.dist(prev[3], motion.angular_velocity.to_tuple()) < .0001
            report['runout'].append([motion.elapsed, loc.to_tuple(), motion.velocity.to_tuple(),
                                     motion.angular_velocity.to_tuple(), str(motion.method)])
        if obstacle and str(motion.method) == 'Brake':
            report.setdefault('brakeAt', [x, motion.elapsed, motion.velocity.length(), motion.angular_velocity.length()])
            assert motion.velocity.length() < report['brakeAt'][2]+.01
            if motion.angular_velocity.length() > .001:
                assert not body.get_component_by_class(u.BeholderEyeControl).is_antimagic_active()
        if motion.elapsed:
            assert (motion.linear_impulse-motion.velocity*5.).length() < .005
            assert (motion.angular_impulse-motion.angular_velocity*50.).length() < .005
            assert motion.field_spent <= 5880.00001
            assert all(f.length() <= n+.001 <= 4910.0011 for f,n in zip(motion.socket_forces,motion.leg_limits))
            ground = motion.contact_force
            grip = u.SystemLibrary.get_console_variable_float_value('beholder.RollGrip')
            assert ground.z >= 0 and math.hypot(ground.x,ground.y) <= grip*ground.z+.001
            report['peakForceN'] = max(report.get('peakForceN',0.), *(f.length() for f in motion.socket_forces))
            report['peakFieldN'] = max(report.get('peakFieldN',0.), motion.field_spent)
            if ground.z > 0.:
                report['peakGrip'] = max(report.get('peakGrip',0.),math.hypot(ground.x,ground.y)/ground.z)
        check_sight(now, rotating)
        y = loc.y + 4200.
        report['rows'][-1].append([y, v.to_tuple(), omega.to_tuple(), skid, pushes])
        report['lateral'] = [min(report['lateral'][0], y), max(report['lateral'][1], y)]
        report['maxSkid'] = max(report['maxSkid'], skid)
        report['maxOmega'] = max(report['maxOmega'], omega.length())
        if rotating:
            assert v.x > 0 and omega.y > 0
            if h > 60. and not pushes and x > .1:
                report['descent'] += 1
                assert len(ids) == 12
            if speed > 50.:
                heading = math.degrees(math.atan2(v.y, v.x))
                report['heading'] = [min(report['heading'][0], heading), max(report['heading'][1], heading)]
            if len(ids) == 6:
                left = sum(f.z for f in forces[:3])
                right = sum(f.z for f in forces[3:])
                assert min(left, right) > .034
                if all(p.x < loc.x for p in tips):
                    stroke = report['strokes'].setdefault(pushes, [x, speed, speed, v.y, v.y, sorted(set(ids))])
                    stroke[2], stroke[4] = speed, v.y
                    if abs(left-right) > .005:
                        report['asymmetric'] += 1
                if all(p.x > loc.x for p in tips):
                    report['braking'] += 1
            if len(report['rows']) > 1:
                prev = report['rows'][-2]
                report['maxStep'] = max(report['maxStep'], math.hypot(x-prev[1], y-prev[-1][0]))
        sites = {(i, j % 3): tips[j] for j, i in enumerate(ids)}
        for k, p in sites.items():
            if k in last_sites:
                report['fixedTipError'] = max(report['fixedTipError'], (last_sites[k]-p).length())
        last_sites.clear()
        last_sites.update(sites)
        if body.actor_has_tag('StandFailed'):
            assert obstacle and report['injected'] <= x
            bx, bt, bv, bw = report['brakeAt']
            assert bx < x < report['wall']-50. and bv > 1. and bw > .01 and motion.elapsed > bt
            assert motion.velocity.length() < .001 and motion.angular_velocity.length() < .001
            assert report['fixedTipError'] < .001
            report['halted'] = x
            report['clearance'] = report['wall']-x-50.
            report['brakeTime'] = motion.elapsed-bt
            press(w, 'BackSpace')
            phase = 'return'
            return
        assert delta >= -1e-5 and h >= 50. and abs(y) < 340
        if cur > 0 and 'tracking' not in report:
            legs = [body.get_editor_property('Driver'+str(i)).get_editor_property('ChildActor')
                    .get_editor_property('Leg7ZLeg') for i in range(8)]
            claws = [l.get_editor_property('HeadModule').get_editor_property('ChildActor')
                     .get_editor_property('HeadMesh') for l in legs]
            assert all(mesh.get_bone_index(bone) >= 0 for mesh in claws for bone, _ in landmarks)
            report['tracking'] = now
        if cur > 0:
            seated = rotating and not ids and all(
                l.get_editor_property('Points')[-1] == u.Vector() for l in legs)
            for i, leg in enumerate(legs):
                eye = leg.get_editor_property('HeadMount').get_world_location()
                report['minEye'] = min(report['minEye'], eye.z-2495.-6.75)
                if seated:
                    report['minSeatedEye'] = min(report['minSeatedEye'], eye.z-2495.-6.75)
                if delta > 0.:
                    report['minRollEye'] = min(report['minRollEye'], eye.z-2495.-6.75)
                if rendered:
                    mount = leg.get_editor_property('HeadMount').get_world_transform()
                    driver = body.get_editor_property('Driver'+str(i)).get_editor_property('ChildActor')
                    angles = driver.get_editor_property('Leg7ZLidCurrent').to_tuple()
                    for digit, (bone, v) in enumerate(landmarks):
                        tip = claws[i].get_socket_transform(bone, u.RelativeTransformSpace.RTS_WORLD).transform_location(v)
                        closed, axis = orbits[digit]
                        expected = mount.transform_location(pivot+(closed-pivot).rotate_angle_axis(angles[digit], axis))
                        err = (tip-expected).length()
                        if err > report.get('maxBoneError', 0.):
                            report.update(maxBoneError=err, worstBone=[cur, i, digit, angles[digit], tip.z, expected.z])
                        if tip.z < 2495.-.01:
                            report.setdefault('below', []).append([cur, i, digit, tip.z-2495., x, h,
                                eye.to_tuple(), leg.get_editor_property('Points')[-1].length(), angles, sorted(set(ids))])
                        report['minToe'] = min(report['minToe'], tip.z-2495.)
                        if seated:
                            report['minSeatedToe'] = min(report['minSeatedToe'], tip.z-2495.)
                        if delta > 0.:
                            report['minRollToe'] = min(report['minRollToe'], tip.z-2495.)
                        if i in ids:
                            target = tips[list(ids).index(i)+digit]
                            report['maxSlip'] = max(report['maxSlip'], (tip-target).length())
            if set(ids) == {0, 2}:
                report['push'] += 1
            if set(ids) == ({1, 3} if case == 'invert' else {4, 6}):
                report['brake'] += 1
            if seated:
                assert not ids
                for leg in legs:
                    assert all(p == u.Vector() for p in leg.get_editor_property('Points'))
                report['coast'] += 1
        if (obstacle or case == 'screen') and x > block_at.get(case, 170.) and 'injected' not in report:
            assert 'UEDPIE_' in cube.get_path_name()
            cube.static_mesh_component.set_mobility(u.ComponentMobility.MOVABLE)
            cube.set_actor_scale3d(u.Vector(.3, 8, 2))
            offset = cube.get_actor_bounds(True)[0]-cube.get_actor_location()
            # Одинаковый запас пути перед стеной в различных фазах оборота.
            wall = 350.+block_at.get(case, 170.)-170.
            cube.set_actor_location(u.Vector(3015.+wall if obstacle else 6170, -4200, 2595)-offset, False, True)
            report['injected'] = x
            if obstacle:
                center, extent = cube.get_actor_bounds(True)
                assert abs(center.x-extent.x-3000.-wall) < .001
                assert v.x > 90. and omega.y > 1. and not ids
                if case == 'block_up':
                    assert v.z > 20.
                elif case == 'block_down':
                    assert v.z < -10.
                elif case == 'block_top':
                    assert abs(v.z) < 6. and h > 54.
                report.update(at=now, wall=wall, angleAt=report['rotation'],
                              runout=[[motion.elapsed, loc.to_tuple(), v.to_tuple(), omega.to_tuple(), str(motion.method)]])
        if not body.actor_has_tag('StandComplete'):
            return
        inverted = case == 'invert'
        assert not obstacle and abs(h-105.) < .01 and abs(up.z-(-1 if inverted else 1)) < .01
        assert (3050 < x < 3180) if inverted else (2750 < x < 3050)
        assert abs(report['rotation']-(3420 if inverted else 3240)) < 12
        assert report['minEye'] > .19 and report['minToe'] > -.01
        assert report['maxSlip'] < .01 and report['fixedTipError'] < .001
        assert report['descent'] and report['braking'] and len(report['strokes']) >= 5
        if case == 'straight':
            assert max(map(abs, report['lateral'])) < 1. and not report['asymmetric']
        else:
            sign = -1 if case == 'mirror' else 1
            assert max(sign*d for d in report['lateral']) > 65.
            assert report['asymmetric'] and report['heading'][0] < -4. and report['heading'][1] > 4.
        if case == 'slip':
            assert report['maxSkid'] > 1.
        assert report['closing'] and report['opening'] and 'finalFace' in report
        assert report['observers'] == list(range(8))
        if hasattr(u, 'DetectSightComponent'):
            assert report['sightSlots'] == list(range(8))
        if case == 'screen':
            assert report['detections'] and abs(report['screenSeen'][0]-6155) < .1
        if rendered:
            assert report['maxBoneError'] < .01
            # Скруглённая огибающая над сложенными когтями добавляет
            # зазор в зоне перехода. Он должен укладываться в её ширину.
            assert .18 < report['minSeatedToe'] < .21+1.15 and report['minSeatedEye'] > 3.
            # Compare world displacement against independently observed velocity,
            # including turning, coasting, and frame boundaries at touchdown.
            moving = [(a, b) for a, b in zip(report['rows'], report['rows'][1:]) if b[1] > a[1]]
            integral = [sum((a[-1][1][i]+b[-1][1][i])*.5*(b[0]-a[0]) for a, b in moving) for i in range(2)]
            report['travelError'] = math.dist((x, y), integral)
            assert report['travelError'] < 12.
        assert min(report['push'], report['brake'], report['coast']) >= (1 if case == 'slow' else 4)
        assert len(ids) == 12 and body.get_editor_property('StanceValid')
        assert set(ids) == ({1, 3, 5, 7} if inverted else {0, 2, 4, 6})
        report['stance'] = sorted(set(ids))
        report['finish'] = loc.to_tuple()
        press(w, 'BackSpace')
        phase = 'return'
    except Exception:
        report['error'] = traceback.format_exc()
        phase = 'end'
        level.editor_request_end_play()


u.EditorPythonScripting.set_keep_python_script_alive(True)
handle = u.register_slate_post_tick_callback(tick)
level.editor_request_begin_play()
