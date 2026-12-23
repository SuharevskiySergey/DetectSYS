"""StrideParity PIE on Lvl_ThirdPerson. Set case=route/wall/root/shaft and tag."""
import json
import math
import time
import traceback
from pathlib import Path

import unreal as u

home = Path(__file__).parent
assert (home/'StrideParity.uproject').exists() and case in ('route', 'wall', 'shaft', 'root')
editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
level = u.get_editor_subsystem(u.LevelEditorSubsystem)
assert not level.is_in_play_in_editor() and not editor.get_game_world()
phase = 'boot'
deadline = time.monotonic()+280
report = {'rows': []}


def obstruct(leg, cube):
    """Place a 3 mm cube in the layer outside the old 1.25 cm radius."""
    frame = leg.get_editor_property('LegRoot').get_world_transform()
    path = [frame.transform_location(p) for p in leg.get_editor_property('Points')]
    total = 0.
    for p, q in zip(path, path[1:]):
        size = (q-p).length()
        if total+size > (8 if case == 'root' else 55):
            mid = (p+q)*.5
            side = (q-p).cross(u.Vector(0, 0, 1))
            probe = mid+side*((3.05 if case == 'root' else 2.12)/side.length())
            assert 'UEDPIE_' in cube.get_path_name()
            cube.static_mesh_component.set_mobility(u.ComponentMobility.MOVABLE)
            cube.set_actor_scale3d(u.Vector(.003, .003, .003))
            cube.set_actor_location(probe, False, True)
            assert (cube.get_actor_location()-probe).length() < .001
            report.update(placed=body.get_actor_location().to_tuple(), probe=probe.to_tuple(),
                          arc=total+size/2, offset=(mid-probe).length())
            return
        total += size
    raise AssertionError('No extended shaft')


def tick(dt):
    global phase, body, ctrl, nav, last, actors
    try:
        world = editor.get_game_world()
        if phase == 'exit':
            if world or level.is_in_play_in_editor():
                return
            report['finalPIE'] = False
            (home/(tag+'.json')).write_text(json.dumps(report))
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
        if phase == 'init':
            actors = {a.get_actor_label(): a for a in u.GameplayStatics.get_all_actors_of_class(world, u.Actor)}
            body = actors['Beholder_Gait_Demo']
            ctrl = actors['Beholder_Gait_Demo_Controller']
            nav = ctrl.get_editor_property('DemoNavigator')
            # The long road and its finish now belong to stand T. Reuse an
            # idle PIE-only marker for the original arena boundary order.
            assert 'UEDPIE_' in ctrl.get_path_name() and not nav.get_editor_property('Active')
            goal = actors['Beholder_Gait_Goal0']
            assert goal.get_world() == world and 'UEDPIE_' in goal.get_path_name()
            goal.root_component.set_mobility(u.ComponentMobility.MOVABLE)
            goal.set_actor_location_and_rotation(u.Vector(2001457, 180, 1310.5), u.Rotator(), False, True)
            assert (goal.get_actor_location()-u.Vector(2001457, 180, 1310.5)).length() < .001
            ctrl.set_editor_property('DemoDestination', goal)
            if case == 'wall':
                assert now < .5
                body.set_actor_location(u.Vector(1360, 320, 104.9979039496), False, True)
            report['origin'] = body.get_actor_location().to_tuple()
            phase = 'run'
            last = -1.
        pos = body.get_actor_location()
        result = ctrl.get_editor_property('DemoResult')
        if case in ('shaft', 'root') and 'placed' not in report and pos.x > -440 and result == 1:
            driver = body.get_editor_property('Driver0').get_editor_property('ChildActor')
            obstruct(driver.get_editor_property('Leg7ZLeg'), actors['SM_Cube2'])
        stance = body.get_editor_property('StanceValid')
        if now-last >= .45 or result < 0 or result == 2:
            report['rows'].append([round(now, 2), *[round(x, 2) for x in pos.to_tuple()], result,
                                   ctrl.get_editor_property('DemoPhase'), nav.get_editor_property('CompletedSegments'), stance])
            last = now
        if 0 <= result < 2 and now < 215.:
            return
        report.update(result=result, finish=pos.to_tuple(), stance=stance, active=nav.get_editor_property('Active'))
        assert result < 0 and not report['active']
        if case in ('root', 'shaft'):
            assert math.dist(report['finish'], report['placed']) < .001
        else:
            assert result == -4 and 1600 < pos.x < 1700 and stance
            if case == 'route':
                assert min(row[2] for row in report['rows']) < 0
        report['passed'] = True
    except Exception:
        report['error'] = traceback.format_exc()
    phase = 'exit'
    level.editor_request_end_play()


u.EditorPythonScripting.set_keep_python_script_alive(True)
handle = u.register_slate_post_tick_callback(tick)
