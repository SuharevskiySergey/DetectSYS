"""Isolated StrideParity only. Inject `cases` and `tag` in the staging runner."""
from pathlib import Path
import json
import time
import traceback
import unreal as u

home = Path(u.Paths.convert_relative_path_to_full(u.Paths.project_dir())).resolve()
assert (home/'StrideParity.uproject').is_file() and home == Path(__file__).resolve().parent
ls = u.get_editor_subsystem(u.LevelEditorSubsystem)
ed = u.get_editor_subsystem(u.UnrealEditorSubsystem)
assert not ls.is_in_play_in_editor() and not ed.get_game_world()
phase = 'begin'


def setup(world, case):
    # These fixtures relocate the original demo before deployment. Stream
    # the road into this PIE world only, without spawning a second body.
    if (home/'Content/BeholderPrototype/Stands/Lvl_BeholderWalk.umap').is_file():
        stream, ok = u.LevelStreamingDynamic.load_level_instance(
            world, '/Game/BeholderPrototype/Stands/Lvl_BeholderWalk', u.Vector(), u.Rotator())
        assert ok
        u.GameplayStatics.flush_level_streaming(world)
        assert stream.is_level_visible()
    actors = {a.get_actor_label(): a for a in u.GameplayStatics.get_all_actors_of_class(world, u.Actor)}
    body = actors['Beholder_Gait_Demo']
    control = actors['Beholder_Gait_Demo_Controller']
    assert control.get_editor_property('DemoPhase') == 0 and 'UEDPIE_' in body.get_path_name()
    control.set_editor_property('DemoDestination', actors['Beholder_Navigation_Goal'])
    z = 1414.9979039496104
    start = u.Vector(8430, 320, z+{'high':50, 'low':-25}.get(case, 0))
    if case == 'road':
        start = u.Vector(13660, 300, z)
    elif case == 'finish':
        goal = actors['Beholder_Navigation_Goal']
        assert goal.actor_has_tag('BeholderWalkFinish')
        p = goal.get_actor_location()
        start = u.Vector(p.x-400, p.y, z)
    elif case in ('long', 'edited'):
        if case == 'long':
            start.z += 50
        else:
            # Reconstruct the historic 19-sphere layout in this isolated
            # PIE world using distant arena primitives for removed spheres.
            xy = [(11510,430),(11530,240),(11370,370),(11480,350),(11490,70),
                  (11690,190),(11700,350),(11360,190),(11620,500),(11850,430),
                  (11860,260),(11750,90),(11600,160),(12060,170),(12000,350),
                  (12150,500),(12230,360),(12120,250),(11760,230)]
            spares = iter(a for name, a in sorted(actors.items())
                          if name.startswith('SM_Cube') and isinstance(a, u.StaticMeshActor)
                          and a.get_actor_location().x < 2000)
            mesh = actors['Sphere2'].static_mesh_component.static_mesh
            for i, (x,y) in enumerate(xy, 1):
                sphere = actors.get('Sphere'+(str(i) if i>1 else '')) or next(spares)
                assert 'UEDPIE_' in sphere.get_path_name()
                component = sphere.static_mesh_component
                component.set_mobility(u.ComponentMobility.MOVABLE)
                component.set_static_mesh(mesh)
                sphere.set_actor_rotation(u.Rotator(),False)
                sphere.set_actor_location(u.Vector(x,y,1610),False,True)
                sphere.set_actor_scale3d(u.Vector(.7,.7,.7))
                component.set_collision_profile_name('BlockAll')
                sphere.set_actor_enable_collision(True)
    elif case not in ('high', 'low', 'level'):
        start = u.Vector(17000, 180, 1815)

        def shape(label, kind, x, y, h, size, pitch=0):
            actor = actors[label]
            assert 'UEDPIE_' in actor.get_path_name()
            component = actor.static_mesh_component
            component.set_mobility(u.ComponentMobility.MOVABLE)
            component.set_static_mesh(u.load_asset('/Engine/BasicShapes/'+kind))
            actor.set_actor_location(start+u.Vector(x,y,h-105), False, True)
            actor.set_actor_rotation(u.Rotator(pitch=pitch), False)
            actor.set_actor_scale3d(u.Vector(*size))
            component.set_collision_profile_name('BlockAll')
            actor.set_actor_enable_collision(True)

        if case == 'edge':
            shape('Sphere7','Cube',130,0,-10,(7,1.94,.2))
        elif case == 'slope':
            shape('Sphere7','Cube',0,0,-10,(8,6,.2),10)
        elif case == 'steps':
            shape('Sphere7','Cube',-180,0,-10,(3.6,5,.2))
            shape('Sphere2','Cube',180,0,10,(3.6,5,.2))
            start.z += 20
        elif case == 'pipes':
            for k, y in enumerate((-105,105)):
                shape(('Cylinder','Cylinder2')[k],'Cylinder',0,y,-65,(1.3,1.3,7),90)
        elif case == 'spheres':
            for label, (x,y) in zip(('Sphere7','Sphere2','Sphere3','Sphere4'),
                                    ((-105,-105),(-105,105),(105,-105),(105,105))):
                shape(label,'Sphere',x,y,-92,(1.84,)*3)
        elif case in ('blocked','retry'):
            shape('Sphere7','Cube',0,0,-10,(8,5,.2))
            if case == 'blocked':
                shape('Sphere2','Cube',155,0,120,(.2,20,3))
            else:
                shape('Sphere2','Cube',151,105,35,(.25,.32,.7))
        else:
            assert case == 'absent'
    body.set_actor_location(start,False,True)
    return body, control, control.get_editor_property('DemoNavigator')


def tick(dt):
    global phase, body, control, nav, case, data, deadline
    try:
        w = ed.get_game_world()
        if phase == 'begin':
            case = cases.pop(0)
            data = dict(case=case, samples=[])
            deadline = time.monotonic()+650
            phase = 'setup'
            ls.editor_request_begin_play()
            return
        if phase == 'end':
            if w or ls.is_in_play_in_editor():
                return
            data['finalPIE'] = False
            (home/('Start43_'+case+'_'+tag+'.json')).write_text(json.dumps(data))
            if cases:
                phase = 'begin'
            else:
                u.unregister_slate_post_tick_callback(handle)
                u.EditorPythonScripting.set_keep_python_script_alive(False)
            return
        assert time.monotonic()<deadline
        if phase == 'setup':
            if not w or not u.GameplayStatics.get_game_state(w) or u.GameplayStatics.get_time_seconds(w)<.18:
                return
            body, control, nav = setup(w,case)
            phase = 'run'
        gait = u.BeholderGaitMathLibrary
        ids, tips, normals, forces = gait.claw_contacts(body)
        _, _, _, slot, cur = gait.surface_contacts(body)
        pos = body.get_actor_location()
        row = dict(t=u.GameplayStatics.get_time_seconds(w), pos=pos.to_tuple(),
                   demo=control.get_editor_property('DemoResult'), nav=nav.get_editor_property('Result'),
                   seg=nav.get_editor_property('CompletedSegments'), slot=slot, cur=cur,
                   valid=body.get_editor_property('StanceValid'),
                   tips=[(i,p.to_tuple()) for i,p in zip(ids,tips)])
        data['samples'].append(row)
        if case == 'finish':
            if 0 <= row['demo'] < 2 and row['t'] < 65:
                return
            goal = control.get_editor_property('DemoDestination').get_actor_location()
            assert row['demo'] == row['nav'] == 2 and row['valid'] and len(ids) == 12
            assert (pos.x-goal.x)**2+(pos.y-goal.y)**2 <= .1**2
        else:
            finish = {'high':8650,'low':8650,'level':8650,'road':15100,'long':15100,'edited':15100,
                      'blocked':17095,'retry':17305}.get(case,17055)
            if row['demo']>=0 and pos.x<finish and row['t']<dict(long=850,edited=850,road=145,blocked=130,retry=320).get(case,65):
                return
    except Exception:
        data['error'] = traceback.format_exc()
    phase = 'end'
    ls.editor_request_end_play()


u.EditorPythonScripting.set_keep_python_script_alive(True)
handle = u.register_slate_post_tick_callback(tick)
