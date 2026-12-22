"""Run in an isolated StrideParity host. Use real PA_Mannequin trace hits."""
import json
import time
import traceback
from pathlib import Path

import unreal as u

home = Path(__file__).parent
assert (home/'StrideParity.uproject').exists()
level = u.get_editor_subsystem(u.LevelEditorSubsystem)
editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
assert not level.is_in_play_in_editor() and not editor.get_game_world()
deadline = time.monotonic()+180
phase = 'boot'
report = {'rows': []}
shots = [('head', 'Head', 50, 900), ('upperarm_l', 'Arm', 50, 867.5),
         ('calf_r', 'Leg', 50, 827.5), ('spine_03', 'Torso', 400, 427.5),
         ('head', 'Head', 400, 0)]


def tick(dt):
    global phase, target, mesh, dummy, rest, index, start, moved, fallen
    try:
        world = editor.get_game_world()
        if phase == 'exit':
            if world or level.is_in_play_in_editor():
                return
            report['finalPIE'] = False
            (home/(tag+'.json')).write_text(json.dumps(report, indent=2))
            u.unregister_slate_post_tick_callback(handle)
            u.EditorPythonScripting.set_keep_python_script_alive(False)
            return
        assert time.monotonic() < deadline
        if phase == 'boot':
            phase = 'init'
            level.editor_request_begin_play()
            return
        if not world or not u.GameplayStatics.get_game_state(world):
            return
        now = u.GameplayStatics.get_time_seconds(world)
        if now < 1.:
            return
        if phase == 'init':
            target, = u.GameplayStatics.get_all_actors_with_tag(world, 'BeholderCombatDummy')
            dummy = target.get_component_by_class(u.BeholderCombatDummy)
            mesh = target.get_component_by_class(u.SkeletalMeshComponent)
            assert dummy and dummy.health == 1000 and not dummy.fallen
            rest = {b: mesh.get_socket_location(b) for b in ('head', 'pelvis', 'hand_l', 'foot_r')}
            report['rest'] = {b: p.to_tuple() for b, p in rest.items()}
            index = 0
            phase = 'hit'
        bone, zone, damage, hp = shots[index]
        if phase == 'hit':
            center = mesh.get_socket_location(bone)
            axis = u.Vector(0, 1, 0) if zone == 'Torso' else u.Vector(-1 if zone == 'Leg' else 1, 0, 0)
            hit = u.SystemLibrary.line_trace_single(world, center+axis*100,
                center-axis*50, u.TraceTypeQuery.ECC_VISIBILITY, False, [], u.DrawDebugTrace.NONE)
            assert hit and target in hit.to_tuple(), (bone, center, str(hit))
            pc = u.GameplayStatics.get_player_controller(world, 0)
            u.GameplayStatics.apply_point_damage(target, damage, axis*(-1), hit, pc, pc, u.DamageType)
            fallen = damage >= 400
            moved = 0.
            report['rows'].append(dict(zone=str(dummy.last_zone), bone=str(dummy.last_bone),
                hp=dummy.health, damage=dummy.last_damage, hits=dummy.hits, falls=dummy.falls,
                down=dummy.fallen, simulated=mesh.is_simulating_physics(dummy.last_bone)))
            assert str(dummy.last_zone) == zone and dummy.hits == index+1 and dummy.health == hp
            assert dummy.fallen == fallen and mesh.is_simulating_physics(dummy.last_bone)
            start = now
            phase = 'wait'
            return
        error = {b: (mesh.get_socket_location(b)-p).length() for b, p in rest.items()}
        row = report['rows'][-1]
        row['speed'] = max(row.get('speed', 0.), mesh.get_physics_linear_velocity(dummy.last_bone).length())
        row['spin'] = max(row.get('spin', 0.), mesh.get_physics_angular_velocity_in_degrees(dummy.last_bone).length())
        row['frames'] = row.get('frames', 0)+1
        moved = max(moved, error['head'] if fallen else max(error.values()))
        report['rows'][-1].update(motion=moved, residual=max(error.values()))
        if now-start < (4.5 if hp == 0 else 3. if fallen else .95):
            return
        assert not dummy.fallen and not mesh.is_simulating_physics(dummy.last_bone)
        assert moved > (45. if fallen else .1) and max(error.values()) < 1., error
        assert dummy.health == (hp or 1000)
        index += 1
        if index < len(shots):
            phase = 'hit'
            return
        assert dummy.falls == 2 and dummy.hits == 5
        report['passed'] = True
    except Exception:
        report['error'] = traceback.format_exc()
    phase = 'exit'
    level.editor_request_end_play()


u.EditorPythonScripting.set_keep_python_script_alive(True)
handle = u.register_slate_post_tick_callback(tick)
