"""One diagnostic in a fresh copied editor project; never saves or applies a pose."""

from dataclasses import asdict
import json
from pathlib import Path
import sys
import time

import unreal


ROOT = Path(__file__).resolve().parent
REPORT = ROOT / 'EyeSweepReport.json'
TRACE = ROOT / 'EyeSweepDriver.txt'
MAP = '/Game/ThirdPerson/Lvl_ThirdPerson.Lvl_ThirdPerson'
PIE_MAP = '/Game/ThirdPerson/UEDPIE_0_Lvl_ThirdPerson.Lvl_ThirdPerson'
LEG = '/Game/BeholderPrototype/PointChain/BP_BeholderPointLeg.BP_BeholderPointLeg_C'


def record(message):
    with TRACE.open('a', encoding='utf-8') as stream:
        stream.write(message + '\n')


def main():
    if (Path(unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_dir())).resolve() != ROOT
            or not (ROOT / 'BeholderEyeSweepHost.uproject').is_file()
            or not (ROOT / 'CopyReceipt.json').is_file()
            or not unreal.SystemLibrary.parse_param(unreal.SystemLibrary.get_command_line(), 'BeholderEyeSweepOnce')
            or TRACE.exists() or REPORT.exists()):
        raise RuntimeError('Eye sweep requires a fresh, explicitly opted-in copied host')
    editor = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)
    level = unreal.get_editor_subsystem(unreal.LevelEditorSubsystem)
    actors = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
    world = editor.get_editor_world()
    if level.is_in_play_in_editor() or editor.get_game_world() is not None or not world or world.get_path_name() != MAP:
        raise RuntimeError('Expected the copied stock map in Edit mode')
    sys.path.insert(0, str(ROOT / 'tools'))
    from beholder_point_chain_unreal_eye_sweep import probe_stock_eye_sweep

    # These actors are intentionally eligible for PIE duplication. Edits exist
    # only in the isolated editor process, never in a saved map or asset.
    cls = unreal.load_class(None, LEG)
    mesh = unreal.load_asset('/Engine/BasicShapes/Cube.Cube')
    if not cls or not mesh:
        raise RuntimeError('Missing stock fixture inputs')
    fixture = []
    for role, klass, pos in (('leg', cls, (8000, 8000, 8000)),
                             ('cube', unreal.StaticMeshActor, (8450, 8000, 8000))):
        tag = 'EyeSweep_' + ROOT.name + '_' + role
        a = actors.spawn_actor_from_class(klass, unreal.Vector(*pos), unreal.Rotator(), False)
        if not a or a.get_world() != world:
            raise RuntimeError('Could not create owned editor fixture: ' + role)
        a.set_editor_property('tags', [unreal.Name(tag)])
        fixture.append((a.get_name(), tag))
        if role == 'cube':
            block = a.get_editor_property('static_mesh_component')
            block.set_mobility(unreal.ComponentMobility.MOVABLE)
            if not block.set_static_mesh(mesh):
                raise RuntimeError('Could not assign stock cube')
            a.set_actor_scale3d(unreal.Vector(.1, .1, .1))
            if block.get_collision_enabled() != unreal.CollisionEnabled.QUERY_AND_PHYSICS:
                raise RuntimeError('Unexpected cube collision mode')

    phase, deadline = 'waiting', time.monotonic() + 75
    handle = None
    owns_pie = False

    def shutdown():
        unreal.unregister_slate_post_tick_callback(handle)
        unreal.EditorPythonScripting.set_keep_python_script_alive(False)

    def finish():
        nonlocal phase, deadline
        if owns_pie and level.is_in_play_in_editor():
            phase, deadline = 'ending', time.monotonic() + 20
            level.editor_request_end_play()
            record('PIE_END_REQUESTED')
        else:
            shutdown()

    def advance(_dt):
        nonlocal phase
        try:
            if time.monotonic() > deadline:
                raise RuntimeError('Deadline exceeded in ' + phase)
            pie = editor.get_game_world()
            if phase == 'ending':
                if not level.is_in_play_in_editor() and pie is None:
                    record('PIE_ENDED')
                    shutdown()
                return
            if not pie or not level.is_in_play_in_editor():
                return
            if pie.get_path_name() != PIE_MAP:
                raise RuntimeError('Unexpected PIE world: ' + pie.get_path_name())
            gs = unreal.GameplayStatics.get_game_state(pie)
            if not gs or not gs.has_begun_play() or unreal.GameplayStatics.get_time_seconds(pie) < 1.0:
                return
            phase = 'probe'
            found = []
            for name, tag in fixture:
                matched = tuple(a for a in unreal.GameplayStatics.get_all_actors_of_class(pie, unreal.Actor)
                                if a.actor_has_tag(unreal.Name(tag)))
                expected = PIE_MAP + ':PersistentLevel.' + name
                if len(matched) != 1 or matched[0].get_world() != pie or matched[0].get_path_name() != expected:
                    raise RuntimeError('PIE did not duplicate the exact owned fixture: ' + tag)
                found.append(matched[0])
            leg, cube = found
            if leg.get_class().get_path_name() != LEG or cube.get_class().get_path_name() != '/Script/Engine.StaticMeshActor':
                raise RuntimeError('Unexpected PIE fixture class')
            sections = tuple(leg.get_editor_property('Sections'))
            if len(sections) != 10 or any(not s or s.get_owner() != leg for s in sections):
                raise RuntimeError('Unexpected owned section inventory')
            sensor = sections[4].get_editor_property('ContactCylinder')
            if sensor.get_collision_enabled() != unreal.CollisionEnabled.NO_COLLISION:
                raise RuntimeError('Expected disabled source sensor before temporary opt-in')
            sections[4].call_method('SetSectionContactSensorEnabled', (True,))
            result, eye = probe_stock_eye_sweep(pie, leg_path=leg.get_path_name(), leg_tag=fixture[0][1],
                                               block_path=cube.get_path_name(), block_tag=fixture[1][1])
            with REPORT.open('x', encoding='utf-8') as stream:
                json.dump({'result': asdict(result), 'eye': eye, 'motion_authorized': False}, stream, indent=2)
            record('RESULT ' + result.status)
            finish()
        except Exception as exc:
            record('DRIVER_ERROR ' + repr(exc))
            if phase == 'ending':
                shutdown()
            else:
                finish()

    handle = unreal.register_slate_post_tick_callback(advance)
    unreal.EditorPythonScripting.set_keep_python_script_alive(True)
    try:
        level.editor_request_begin_play()
        owns_pie = True
        record('PIE_BEGIN_REQUESTED')
    except Exception:
        shutdown()
        raise


main()
