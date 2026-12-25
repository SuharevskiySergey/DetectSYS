"""DetectSys in isolated UE 5.9 PIE. The runner supplies case and tag."""
import json
import math
import time
import traceback
from pathlib import Path

import unreal as u


home = Path(u.Paths.convert_relative_path_to_full(u.Paths.project_dir())).resolve()
assert (home/'StrideParity.uproject').is_file() and Path(__file__).resolve().parent == home
assert case in ('arena', 'wall', 'player', 'slow', 'fast')
level = u.get_editor_subsystem(u.LevelEditorSubsystem)
editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
assert not level.is_in_play_in_editor() and not editor.get_game_world()
deadline = time.monotonic()+360
V = u.Vector
state = u.DetectState
report = dict(case=case, rows=[], images=[])
phase = 'boot'
last = -1.


def detector(actor):
    component, = actor.get_components_by_class(u.DetectSightComponent)
    assert component == actor.get_editor_property('DetectSys')
    assert component.get_editor_property('use_beholder_eyes')
    assert len(actor.get_components_by_class(u.BeholderMainLid)) == 6
    return component


def summon(w, cls, path):
    before = set(u.GameplayStatics.get_all_actors_of_class(w, cls))
    u.SystemLibrary.execute_console_command(w, 'summon '+path, u.GameplayStatics.get_player_controller(w, 0))
    a, = set(u.GameplayStatics.get_all_actors_of_class(w, cls)) - before
    assert a.get_world() == w and 'UEDPIE_' in a.get_path_name()
    return a


def block(w, pos, size):
    cube = summon(w, u.StaticMeshActor, '/Script/Engine.StaticMeshActor')
    mesh = cube.static_mesh_component
    mesh.set_mobility(u.ComponentMobility.MOVABLE)
    mesh.set_static_mesh(u.load_asset('/Engine/BasicShapes/Cube'))
    mesh.set_collision_profile_name('BlockAllDynamic')
    cube.set_actor_scale3d(size*.01)
    cube.set_actor_location_and_rotation(pos, u.Rotator(), False, True)
    return cube


def shot(w, name):
    if case != 'arena':
        return
    path = home/(tag+'_'+name+'.png')
    report['images'].append(path.name)
    u.SystemLibrary.execute_console_command(w, 'Shot -nosuffix filename='+path.as_posix())


def watch_wall(w, now):
    global phase, stand, sensors
    tagged = u.GameplayStatics.get_all_actors_with_tag(w, 'BeholderStand')
    if phase == 'return':
        if tagged:
            return False
        assert body.get_editor_property('StanceValid') and sight.read_contact(dummy).target == dummy
        return True
    if phase == 'find':
        if len(tagged) != 2:
            return False
        stand, = [a for a in tagged if a.get_class() == body.get_class()]
        sensors = detector(stand)
        report.update(watchers=[], inverse=0, upright=0)
        phase = 'wall'
    assert not stand.actor_has_tag('StandFailed'), now
    if not stand.get_editor_property('StanceValid'):
        return False
    locked = [i for i, x in enumerate(stand.get_editor_property('FootShares')) if x > 0.]
    watching = [i for i in range(8) if sensors.read_view(i).half_angle > 0.]
    report['rows'].append([now, locked, watching])
    assert not set(locked).intersection(watching), report['rows'][-1]
    report['watchers'] = sorted(set(watching).union(report['watchers']))
    if locked == [1, 3, 5, 7] and watching == [0, 2, 4, 6]:
        report['inverse'] += 1
    if locked == [0, 2, 4, 6] and watching == [1, 3, 5, 7]:
        report['upright'] += 1
    if stand.actor_has_tag('StandComplete'):
        assert report['watchers'] == list(range(8)) and report['inverse'] and report['upright']
        u.SystemLibrary.execute_console_command(w, 'beholder.Stand 0')
        phase = 'return'
    return False


def run(w, now):
    global phase, body, sight, dummy, eyes, barrier, changed, old, player, stats, test, initial
    if phase == 'setup':
        if now < .4:
            return False
        actors = {a.get_actor_label(): a for a in u.GameplayStatics.get_all_actors_of_class(w, u.Actor)}
        body = actors['Beholder_Gait_Demo']
        dummy = actors['CombatDummy_Manny']
        sight = detector(body)
        eyes = body.get_component_by_class(u.BeholderEyeControl)
        if not eyes or not body.get_editor_property('StanceValid'):
            assert now < 20.
            return False
        phase = 'acquire'
        initial = body.get_actor_location().to_tuple()
    assert math.dist(initial, body.get_actor_location().to_tuple()) < .001
    assert not dummy.get_component_by_class(u.BeholderCombatDummy).hits
    if phase in ('wall', 'find', 'return'):
        return watch_wall(w, now)
    assert body.get_editor_property('StanceValid') and not eyes.charging_count()
    c = sight.read_contact(dummy)
    views = [sight.read_view(i) for i in range(8)]
    active = [i for i, v in enumerate(views) if v.half_angle > 0.]
    assert all(i % 2 for i in active)
    report['rows'].append([now, phase, str(c.state), c.attention, c.threshold, c.eye_mask,
                           c.gain_per_second, c.last_seen.to_tuple(), active, eyes.main_eye_face])
    assert not any(eyes.read_eye(i).shots for i in range(8))
    if phase == 'acquire':
        assert now < 35., report['rows'][-1]
        if c.state == state.UNNOTICED:
            return False
        assert c.eye_mask == 1 << 5 and 90. <= c.threshold <= 120. and c.gain_per_second > 0.
        assert c.threshold == report.setdefault('threshold', c.threshold)
        assert len(sight.read_contacts()) == 1 and not c.known_mage
        if c.state == state.SUSPICIOUS:
            assert not c.target and not views[5].target and c.attention < c.threshold
            report.setdefault('first', now)
            if not report['images'] and c.attention >= .4*c.threshold:
                shot(w, 'suspicion')
            return False
        assert 'first' in report and c.state == state.DETECTED and c.target == dummy == views[5].target
        assert active == [1, 3, 5, 7] and eyes.read_eye(5).target == dummy
        assert all(v.half_angle == 60. and v.axis.z > 0 for v in views[1::2])
        assert views[5].focus == c.last_seen and c.attention == c.threshold
        assert not eyes.charge_beam(5, .5, .3)
        report.update(detected=now, fullGain=c.gain_per_second)
        if case == 'wall':
            u.SystemLibrary.execute_console_command(w, 'beholder.Stand 7')
            phase = 'find'
            return False
        if case == 'player':
            path = '/Game/ThirdPerson/Blueprints/BP_ThirdPersonCharacter.BP_ThirdPersonCharacter_C'
            klass = u.load_class(None, path)
            player = summon(w, klass, path)
            player.get_component_by_class(u.CharacterMovementComponent).disable_movement()
            player.set_actor_location_and_rotation(V(-820, -40, 174), u.Rotator(), False, True)
            stats, = [p for p in player.get_components_by_class(u.ActorComponent)
                      if p.get_class().get_name() == 'BPC_Sercher_Stats_C']
            report['weight'] = stats.get_editor_property('Weight_To_See')
            assert report['weight'] == 30.
            phase, changed = 'two', now
            return False
        if case in ('slow', 'fast'):
            # A stationary object above the shell can be seen by several eyes.
            dummy.set_actor_hidden_in_game(True)
            test = block(w, body.get_actor_location()+V(0, 0, 900), V(65, 65, 170))
            test.set_editor_property('tags', ['DetectTarget'])
            phase, changed = 'shared', now
            return False
        shot(w, 'detected')
        phase, changed = 'clear', now
        return False
    if phase == 'shared':
        shared = sight.read_contact(test)
        assert now-changed < 30., (shared.state, shared.eye_mask)
        if shared.state == state.UNNOTICED:
            return False
        assert shared.eye_mask.bit_count() >= 2, shared.eye_mask
        assert shared.threshold == report.setdefault('sharedThreshold', shared.threshold)
        assert shared.gain_per_second > 0.
        if 'rate' not in report:
            report.update(rate=shared.gain_per_second, at=now, firstAmount=shared.attention, mask=shared.eye_mask)
        assert abs(shared.gain_per_second-report['rate']) < .001
        if shared.state != state.DETECTED:
            assert abs(shared.attention-report['firstAmount']-(now-report['at'])*report['rate']) < .01
            return False
        gains = sorted((v.gain_per_second for v in views if v.target == test), reverse=True)
        assert len(gains) == shared.eye_mask.bit_count(), (gains, shared.eye_mask)
        assert abs(sum(x/2**i for i, x in enumerate(gains))-report['rate']) < .001
        assert gains[0] < report['rate'] < 2*gains[0]
        report.update(gains=gains, detectedAt=now)
        test.set_editor_property('tags', ['DetectTarget', 'DetectAttacking'])
        phase = 'attack'
        return False
    if phase == 'attack':
        hit = sight.read_contact(test)
        assert hit.target == test and not hit.known_mage
        assert abs(hit.gain_per_second-1.5*report['rate']) < .001
        report['attackRate'] = hit.gain_per_second
        test.set_editor_property('tags', ['DetectTarget'])
        for sun in u.GameplayStatics.get_all_actors_of_class(w, u.DirectionalLight):
            sun.set_actor_hidden_in_game(True)
        phase = 'shade'
        return False
    if phase == 'shade':
        hit = sight.read_contact(test)
        assert hit.target == test and 0. < hit.gain_per_second < report['rate']
        report['shadeRate'] = hit.gain_per_second
        test.set_actor_scale3d(test.get_actor_scale3d()*.5)
        phase = 'small'
        return False
    if phase == 'small':
        hit = sight.read_contact(test)
        assert hit.target == test and 0. < hit.gain_per_second < report['shadeRate']
        report['smallRate'] = hit.gain_per_second
        test.set_actor_location(body.get_actor_location()+V(460, -410, 370), False, True)
        phase = 'handoff'
        return False
    if phase == 'handoff':
        hit = sight.read_contact(test)
        assert hit.target == test and hit.threshold == report['sharedThreshold']
        assert hit.eye_mask == 1 << 5 and views[5].target == test, hit.eye_mask
        report['singleRate'] = hit.gain_per_second
        sight.end_combat()
        test.set_editor_property('tags', ['DetectTarget', 'DetectCasting'])
        phase = 'new_cast'
        return False
    if phase == 'new_cast':
        hit = sight.read_contact(test)
        assert hit.state == state.SUSPICIOUS and hit.known_mage and not hit.target
        assert 90. <= hit.threshold <= 120.
        report['newThreshold'] = hit.threshold
        test.set_actor_hidden_in_game(True)
        phase, changed = 'memory', now
        return False
    if phase == 'memory':
        hit = sight.read_contact(test)
        assert hit.known_mage and not hit.eye_mask and not hit.target
        assert now-changed < 5.
        if hit.state != state.UNNOTICED:
            return False
        sight.end_combat()
        assert not sight.read_contact(test).known_mage
        return True
    if phase == 'two':
        other = sight.read_contact(player)
        assert now-changed < 30., (other.state, other.eye_mask)
        if other.state != state.DETECTED:
            return False
        assert other.eye_mask & 2 and views[1].target == player and views[5].target == dummy
        assert len(sight.read_contacts()) == 2 and c.target == dummy and not other.known_mage
        report.update(playerEyes=other.eye_mask, playerGain=other.gain_per_second)
        stats.set_editor_property('Weight_To_See', 0.)
        phase, changed = 'hidden', now
        return False
    if phase == 'hidden':
        assert sight.read_contact(player).state == state.LOST and c.target == dummy
        stats.set_editor_property('Weight_To_See', 30.)
        player.set_actor_location(V(-200, 450, 3600), False, True)
        phase = 'far'
        return False
    if phase == 'far':
        assert sight.read_contact(player).state == state.LOST and not sight.read_contact(player).eye_mask
        player.set_actor_location(body.get_actor_location()-V(0, 0, 500), False, True)
        phase = 'blind'
        return False
    if phase == 'blind':
        assert not sight.read_contact(player).eye_mask
        player.destroy_actor()
        phase = 'destroyed'
        return False
    if phase == 'destroyed':
        assert len(sight.read_contacts()) == 1 and c.target == dummy
        return True
    if phase == 'clear':
        if now-changed < .65:
            return False
        barrier = block(w, V(-220, 146, 75), V(22, 275, 150))
        phase, changed = 'partial', now
        return False
    if phase == 'partial':
        assert c.state == state.DETECTED and 0. < c.gain_per_second < report['fullGain'], report['rows'][-1]
        report['partialGain'] = c.gain_per_second
        if now-changed < .5:
            return False
        old = c
        barrier.set_actor_scale3d(V(.22, 2.75, 4.))
        dummy.set_editor_property('tags', [*dummy.get_editor_property('tags'), 'DetectCasting'])
        phase, changed = 'covered', now
        return False
    if phase == 'covered':
        assert c.state == state.LOST and not c.eye_mask and not c.target and not views[5].target
        assert not c.known_mage and old.last_seen == c.last_seen and old.seen_at == c.seen_at
        assert old.threshold == c.threshold and 0. < c.attention < old.attention
        report.setdefault('blocked', now)
        if now-changed >= .8 and len(report['images']) == 2:
            shot(w, 'lost')
        if now-changed < 1.:
            return False
        report['remaining'] = c.attention
        dummy.set_editor_property('tags', ['BeholderCombatDummy'])
        # Keep the wall solid. Move it physically out of the line of sight
        # so the captured frame and the visibility test agree.
        barrier.set_actor_location(V(-220, 900, 75), False, True)
        phase, changed = 'reseen', now
        return False
    if phase == 'reseen':
        assert c.target == dummy and c.threshold == old.threshold and not c.known_mage and c.eye_mask == 32
        dummy.set_editor_property('tags', ['BeholderCombatDummy', 'DetectCasting'])
        phase = 'spell'
        return False
    if phase == 'spell':
        assert c.known_mage and c.target == dummy and c.gain_per_second > report['fullGain']*1.6
        report['spellGain'] = c.gain_per_second
        dummy.set_editor_property('tags', ['BeholderCombatDummy'])
        # Force a side facing away, then require an autonomous transfer.
        assert eyes.set_main_eye(1, 1.)
        phase, changed = 'turn', now
        return False
    if phase == 'turn':
        assert c.known_mage and now-changed < 12.
        if eyes.main_eye_face == 1:
            report['away'] = now
        if 'away' not in report or eyes.main_eye_face == 1 or eyes.main_eye_opening != 1.:
            return False
        globe, = [m for m in body.get_components_by_class(u.ProceduralMeshComponent)
                  if m.component_has_tag('BeholderGlobe')]
        origin = globe.get_world_transform().transform_location(V(.441, 0, 0))
        delta = c.last_seen-origin
        if delta.dot(globe.get_forward_vector()) < delta.length()*.707107:
            return False
        assert eyes.is_antimagic_active()
        report['mageFace'] = eyes.main_eye_face
        shot(w, 'mage')
        phase, changed = 'hold', now
        return False
    if phase == 'hold':
        if now-changed < .5:
            return False
        barrier.set_actor_location(V(-220, 146, 75), False, True)
        phase, changed = 'decay', now
        return False
    if phase == 'decay':
        assert now-changed < 8. and c.known_mage and not c.eye_mask and not c.target
        if c.state != state.UNNOTICED:
            return False
        assert c.attention == 0. and c.seen_at < 0 and not sight.read_contacts()
        report['decayTime'] = now-changed
        sight.end_combat()
        assert not sight.read_contact(dummy).known_mage
        assert all((home/p).stat().st_size > 1000 for p in report['images'])
        return True
    raise AssertionError(phase)


def tick(dt):
    global phase, last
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
        if now == last:
            return
        last = now
        assert now < 180.
        if not run(w, now):
            return
    except Exception:
        report.update(error=traceback.format_exc(), failedPhase=phase)
    phase = 'end'
    if level.is_in_play_in_editor():
        level.editor_request_end_play()


u.EditorPythonScripting.set_keep_python_script_alive(True)
handle = u.register_slate_post_tick_callback(tick)
