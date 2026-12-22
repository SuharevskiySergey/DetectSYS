"""Isolated StrideParity PIE. Assign tag and case=attack/render/block/stop."""
import json
import math
import time
import traceback
from pathlib import Path

import unreal as u

home = Path(__file__).parent
assert (home/'StrideParity.uproject').exists()
assert case in ('attack', 'render', 'block', 'stop')
level = u.get_editor_subsystem(u.LevelEditorSubsystem)
editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
assert not level.is_in_play_in_editor() and not editor.get_game_world()
deadline = time.monotonic()+300
phase = 'boot'
report = {'rows': [], 'hits': [], 'folds': 0, 'peak': 0.}


def tick(dt):
    global phase, body, ctrl, nav, target, dummy, legs, mesh, head, cube, last, changed, feet, folded
    try:
        w = editor.get_game_world()
        if phase == 'exit':
            if w or level.is_in_play_in_editor():
                return
            report['finalPIE'] = False
            (home/(tag+'.json')).write_text(json.dumps(report, indent=2))
            u.unregister_slate_post_tick_callback(handle)
            u.EditorPythonScripting.set_keep_python_script_alive(False)
            return
        assert time.monotonic() < deadline
        if phase == 'boot':
            level.editor_request_begin_play()
            phase = 'init'
            return
        if not w or not u.GameplayStatics.get_game_state(w):
            return
        now = u.GameplayStatics.get_time_seconds(w)
        if phase == 'init':
            actors = {a.get_actor_label(): a for a in u.GameplayStatics.get_all_actors_of_class(w, u.Actor)}
            body, ctrl = actors['Beholder_Gait_Demo'], actors['Beholder_Gait_Demo_Controller']
            nav = ctrl.get_editor_property('DemoNavigator')
            target = actors['CombatDummy_Manny']
            assert 'UEDPIE_' in ctrl.get_path_name()
            if ctrl.get_editor_property('DemoDestination') != target:
                assert ctrl.get_editor_property('DemoDestination') == actors['Beholder_Navigation_Goal']
                ctrl.set_editor_property('DemoDestination', target)
            cube = actors['SM_Cube2']
            dummy = target.get_component_by_class(u.BeholderCombatDummy)
            mesh = target.get_component_by_class(u.SkeletalMeshComponent)
            last, folded, feet = -1., True, None
            report['origin'] = body.get_actor_location().to_tuple()
            phase = 'approach'
        if now < 1.:
            return
        pos = body.get_actor_location()
        result = ctrl.get_editor_property('DemoResult')
        stance = body.get_editor_property('StanceValid')
        dist = math.hypot(pos.x, pos.y)
        if now-last >= .45 or result < 0:
            report['rows'].append([round(now, 3), pos.to_tuple(), result, nav.get_editor_property('CompletedSegments'),
                                   stance, nav.get_editor_property('AttackRange'), dummy.hits, dummy.health,
                                   nav.get_editor_property('Result'), nav.get_editor_property('Redirects')])
            last = now
        assert now < 105 and (result >= 0 or phase == 'stopped')
        if phase == 'approach':
            if dist > 221 or not stance or not nav.get_editor_property('Active'):
                return
            assert nav.get_editor_property('CommandGoal') == target
            legs = [body.get_editor_property('Driver'+str(i)).get_editor_property('ChildActor')
                    .get_editor_property('Leg7ZLeg') for i in range(8)]
            head = mesh.get_socket_location('head')
            phase = 'fight'
        lengths = [(leg.get_editor_property('HeadMount').get_world_location() -
                    leg.get_editor_property('LegRoot').get_world_location()).length() for leg in legs]
        slot = max(range(1, 8, 2), key=lambda i: lengths[i])
        reach = lengths[slot]
        report['reach'] = max(report.get('reach', 0.), reach)
        report['peak'] = max(report['peak'], (mesh.get_socket_location('head')-head).length())
        if reach > 1.:
            assert stance and sum(v > 1. for v in lengths[1::2]) == 1
            shares = body.get_editor_property('FootShares')
            assert len(shares) == 8 and all((v > 0.) == (i % 2 == 0) for i, v in enumerate(shares))
            basis = [leg.get_editor_property('HeadMount').get_world_location().to_tuple() for leg in legs[::2]]
            if feet is None:
                feet = basis
                report['stance'] = pos.to_tuple()
            assert max(map(math.dist, feet, basis)) < .001 and math.dist(report['stance'], pos.to_tuple()) < .001
            folded = False
        elif reach < .001 and not folded:
            report['folds'] += 1
            folded = True
        if dummy.hits > len(report['hits']):
            assert dummy.hits == len(report['hits'])+1 and reach > 75 and phase == 'fight'
            report['hits'].append([now, slot, reach, str(dummy.last_bone), dummy.health, dummy.fallen])
            assert dummy.fallen and dummy.health == max(0, 1000-260*dummy.hits)
            points = legs[slot].get_editor_property('Points')
            assert len(points) == 41 and max((p-points[40]*(i/40.)).length() for i, p in enumerate(points)) < .001
            if case == 'render':
                # The animated bone and the collision model must arrive together.
                leg = legs[slot]
                module = leg.get_editor_property('HeadModule').get_editor_property('ChildActor')
                claw = module.get_editor_property('HeadMesh')
                bone = claw.get_socket_transform('Circle_004', u.RelativeTransformSpace.RTS_WORLD)
                actual = bone.transform_location(u.Vector(-.002413831426, 1.399659140579, 1.405110819841))
                mount = leg.get_editor_property('HeadMount').get_world_transform()
                model = mount.transform_location(u.Vector(.054568918, .099432050, 76.581801432))
                report.setdefault('tipError', []).append((actual-model).length())
                assert report['tipError'][-1] < .1
        if phase == 'fight' and case in ('block', 'stop') and 'blockCenter' not in report and reach > 25:
            changed = now
            if case == 'stop':
                nav.call_method('HaltNavigation', ())
                report['held'] = lengths
                phase = 'stopped'
            else:
                assert 'UEDPIE_' in cube.get_path_name()
                cube.static_mesh_component.set_mobility(u.ComponentMobility.MOVABLE)
                # SM_Cube has its pivot in a corner, not in the centre.
                cube.set_actor_scale3d(u.Vector(.24, .9, .8))
                center = u.Vector(pos.x*.33, pos.y*.33, 135)
                offset = cube.get_actor_bounds(True)[0]-cube.get_actor_location()
                cube.set_actor_location(center-offset, False, True)
                assert (cube.get_actor_bounds(True)[0]-center).length() < .001
                report['blockCenter'] = center.to_tuple()
                phase = 'blocked'
            return
        if phase == 'stopped':
            assert not dummy.hits and math.dist(lengths, report['held']) < .001 and not nav.get_editor_property('Active')
            if now-changed < 3:
                return
        elif phase == 'blocked':
            assert not dummy.hits and dummy.health == 1000
            if now-changed < 4:
                return
            assert folded and report['folds'] == 1
            cube.set_actor_enable_collision(False)
            phase = 'fight'
            return
        elif dummy.hits < (4 if case == 'render' else 2) or not folded or dummy.fallen:
            return
        else:
            assert report['peak'] > 45 and report['folds'] >= dummy.hits
            if case == 'render':
                assert dummy.health == 1000
        report.update(passed=True, finish=pos.to_tuple(), time=now)
    except Exception:
        report['error'] = traceback.format_exc()
    phase = 'exit'
    level.editor_request_end_play()


u.EditorPythonScripting.set_keep_python_script_alive(True)
handle = u.register_slate_post_tick_callback(tick)
