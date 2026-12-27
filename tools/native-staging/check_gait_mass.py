"""UE 5.9, временный StrideParity. Драйвер передаёт уникальный tag и флаг render."""
import json
import time
import traceback
from pathlib import Path

import unreal as u


home = Path(u.Paths.convert_relative_path_to_full(u.Paths.project_dir())).resolve()
assert home == Path(__file__).resolve().parent and (home/'StrideParity.uproject').is_file()
editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
level = u.get_editor_subsystem(u.LevelEditorSubsystem)
assert not editor.get_game_world() and not level.is_in_play_in_editor()
report = dict(rows=[], peakStretch=0., peakRate=0., peakTension=0., spinError=0., fallError=0.)
phase = 'boot'
deadline = time.monotonic()+160
last = -1.
up = u.Vector(0, 0, 1)
zero = u.Vector()


def totals(rig):
    """Импульсы относительно общего центра, из мировых координат и скоростей."""
    parts = [(rig.get_actor_location(), rig.body_velocity, 500.)]
    parts.extend((h.position, h.velocity, 10.) for h in rig.hands)
    center = sum((p*m for p, v, m in parts), zero)/580.
    linear = sum((v*m for p, v, m in parts), zero)/580.
    spin = rig.omega*50.+sum(((p-center).cross(v-linear)*(.0001*m) for p, v, m in parts), zero)
    return center, linear, spin


def fixed(rig, slot, hold):
    old = rig.hands[slot]
    p, v = old.position, old.velocity
    result = rig.set_fixed_grip(slot, hold)
    hand = rig.hands[slot]
    assert hand.anchored == hold and hand.position == p
    if hold:
        assert hand.velocity.length() == 0. and (result+v*.1).length() < .00001
    else:
        assert hand.velocity == v and result.length() == 0.
    return result


def check(now, world):
    global phase, body, stand, free, hang, pair, start, initial, previous, caught
    def console(mode):
        u.SystemLibrary.execute_console_command(world, 'beholder.Inertia '+mode)
        return [a for a in u.GameplayStatics.get_all_actors_of_class(world, u.BeholderInertialRig)
                if a.draw_rig]

    if phase == 'setup':
        body, = [a for a in u.GameplayStatics.get_all_actors_of_class(world, u.Actor)
                 if a.get_actor_label() == 'Beholder_Gait_Demo']
        if not body.get_editor_property('StanceValid') or body.get_editor_property('GaitActive'):
            return False
        assert u.BeholderGaitMathLibrary.gait_motion(body).suppressed
        demo, = console('stand')
        assert [i for i, h in enumerate(demo.hands) if h.anchored] == [0, 2, 4, 6]
        demo, = console('hang')
        assert [i for i, h in enumerate(demo.hands) if h.anchored] == [1]
        pair, = console('pair')
        assert [i for i, h in enumerate(pair.hands) if h.anchored] == [1, 5]
        if render:
            cam, = [a for a in u.GameplayStatics.get_all_actors_of_class(world, u.CameraActor)
                    if a.get_actor_label() == 'Beholder_Gait_Camera']
            assert 'UEDPIE_' in cam.get_path_name()
            eye = u.Vector(500, -950, -100)
            focus = pair.get_actor_location()+pair.draw_offset-up*155.
            cam.set_actor_location_and_rotation(focus+eye, (-eye).rotator(), False, True)
            cam.camera_component.set_field_of_view(52.)
            u.GameplayStatics.get_player_controller(world, 0).set_view_target_with_blend(cam)
            report['images'] = []
        stand, free, hang = [u.BeholderInertialRig.from_stance(body) for _ in range(3)]
        assert stand and free and hang
        initial = [h.position for h in stand.hands]
        assert [i for i, h in enumerate(stand.hands) if h.anchored] == [0, 2, 4, 6]
        assert not free.request_drive(-1, zero) and not free.request_drive(8, zero)
        for i in (0, 2, 4, 6):
            fixed(free, i, False)
            fixed(hang, i, False)
        fixed(hang, 1, True)
        for i in (1, 3, 5, 7):
            assert hang.request_drive(i, zero)
            assert free.request_drive(i, zero)
        assert free.request_drive(1, u.Vector(-75, 115, 20))
        assert free.request_field(up*10000., zero)
        previous = [h.drive for h in free.hands]
        start = totals(free)[0]
        phase = 'drop'
        return False

    t, dt = free.elapsed, free.step_seconds
    if not dt:
        return False
    assert abs(t-stand.elapsed) < 1.e-7 and abs(t-hang.elapsed) < 1.e-7
    assert not report['rows'] or abs(t-report['rows'][-1][0]-dt) < .00001
    if render and len(report['images']) < 3 and t >= (.15, .55, 1.1)[len(report['images'])]:
        image = home/(tag+'_'+str(len(report['images']))+'.png')
        u.SystemLibrary.execute_console_command(world, 'Shot -nosuffix filename='+image.as_posix())
        report['images'].append(image.name)
    support = sum((h.support_impulse for h in stand.hands), zero)/dt
    assert (support-up*5684.).length() < .01, support
    for i, h in enumerate(stand.hands):
        assert (initial[i]-h.position).length() < .001
        if h.anchored:
            assert abs(h.support_impulse.z/dt-1421.) < .02
    assert hang.hands[1].position == initial[1]
    report['peakTension'] = max(report['peakTension'], hang.hands[1].tension_impulse/dt)
    for rig in (stand, free, hang, pair):
        report['peakStretch'] = max(report['peakStretch'], rig.max_stretch_cm)
        report['peakRate'] = max(report['peakRate'], rig.peak_drive_rate)
    assert pair.hands[1].position == initial[1] and pair.hands[5].position == initial[5]
    report['pairTension'] = max(report.get('pairTension', 0.),
                                min(pair.hands[i].tension_impulse/dt for i in (1, 5)))
    assert report['peakStretch'] < .0001, report['peakStretch']
    for i, h in enumerate(free.hands):
        assert h.drive.length() <= h.drive_limit+.0001
        report['peakRate'] = max(report['peakRate'], (h.drive-previous[i]).length()/dt)
        previous[i] = h.drive
    assert report['peakRate'] < 3500.01, report['peakRate']
    c, v, spin = totals(free)
    report['rows'].append([t, dt, phase, c.to_tuple(), v.to_tuple(), spin.to_tuple(),
                           free.field_spent, free.omega.to_tuple(), hang.hands[1].tension_impulse,
                           support.z, free.get_actor_location().to_tuple()])
    if phase == 'drop':
        assert free.field_spent == 0.
        report['spinError'] = max(report['spinError'], spin.length())
        report['fallError'] = max(report['fallError'], (c-start+up*(490.*t*t)).length())
        assert (v+up*(980.*t)).length() < .001 and report['fallError'] < .001
        assert report['spinError'] < .0001
        if t >= 1.35:
            assert report['peakTension'] > 4910. and free.omega.length() > .001
            assert report['pairTension'] > 0.
            assert u.BeholderGaitMathLibrary.suppress_telekinesis(body, False)
            phase = 'brake'
    elif phase == 'brake':
        assert abs(free.field_spent-6820.8) < .001
        assert abs(pair.field_spent-6820.8) < .001
        prev = u.Vector(*report['rows'][-2][4])
        assert (v-prev-up*(196.*dt)).length() < .001
        if t >= 1.7:
            assert u.BeholderGaitMathLibrary.suppress_telekinesis(body, True)
            phase = 'off'
    elif phase == 'off':
        assert free.field_spent == 0.
        prev = u.Vector(*report['rows'][-2][4])
        assert (v-prev+up*(980.*dt)).length() < .001
        impulse = fixed(free, 3, True)
        assert impulse.length() > 1.
        assert ((totals(free)[1]-v)*5.8-impulse).length() < .001
        caught = free.hands[3].position
        report['captureImpulse'] = impulse.to_tuple()
        phase = 'caught'
    else:
        assert free.hands[3].position == caught
        fixed(free, 3, False)
        assert not console('off')
        if render:
            assert len(report['images']) == 3 and all((home/p).stat().st_size > 1000 for p in report['images'])
        assert body.get_editor_property('StanceValid')
        report['support'] = support.z
        return True
    return False


def tick(delta):
    global phase, last
    try:
        world = editor.get_game_world()
        if phase == 'end':
            if world or level.is_in_play_in_editor():
                return
            u.unregister_slate_post_tick_callback(handle)
            report.update(passed='error' not in report, finalPIE=False)
            (home/(tag+'.json')).write_text(json.dumps(report))
            u.EditorPythonScripting.set_keep_python_script_alive(False)
            return
        assert time.monotonic() < deadline
        if phase == 'boot':
            phase = 'setup'
            level.editor_request_begin_play()
            return
        if not world or not u.GameplayStatics.get_game_state(world):
            assert phase == 'setup'
            return
        now = u.GameplayStatics.get_time_seconds(world)
        if now == last or now < .35:
            return
        last = now
        assert now < 40.
        if not check(now, world):
            return
    except Exception:
        report.update(error=traceback.format_exc(), failedPhase=phase)
    phase = 'end'
    if level.is_in_play_in_editor():
        level.editor_request_end_play()


u.EditorPythonScripting.set_keep_python_script_alive(True)
handle = u.register_slate_post_tick_callback(tick)
