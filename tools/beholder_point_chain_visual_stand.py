"""Manual editor-only controls for Lvl_BeholderPointChainStand (no Tick)."""

from pathlib import Path
import re
import sys

import unreal


_MAP = '/Game/BeholderPrototype/PointChain/Stand/Lvl_BeholderPointChainStand'
_LEG = '/Game/BeholderPrototype/PointChain/BP_BeholderPointLeg.BP_BeholderPointLeg_C'
_SESSION = '_beholder_point_chain_visual_stand_track'


def run(command):
    from beholder_point_chain_unreal_track import (
        _read_points, preflight_unreal_blueprint_retraction_track,
        prepare_unreal_retraction_track, prototype_obstacle_object_types, step_unreal_blueprint_retraction_track,
    )

    if command not in ('init', 'in', 'out'):
        raise ValueError('Use init, in or out')
    world = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world()
    if not world or not re.fullmatch(_MAP.rsplit('/', 1)[0] + r'/UEDPIE_\d+_Lvl_BeholderPointChainStand'
                                     r'\.Lvl_BeholderPointChainStand', world.get_path_name()):
        raise RuntimeError('Controls are available only in Play on Lvl_BeholderPointChainStand')
    cls = unreal.load_class(None, _LEG)
    legs = unreal.GameplayStatics.get_all_actors_of_class(world, cls)
    if len(legs) != 1 or legs[0].get_world() != world or legs[0].get_class() != cls:
        raise RuntimeError('Expected exactly one live point-chain leg')
    leg = legs[0]
    options = dict(object_types=prototype_obstacle_object_types(), max_joint_bend_degrees=10.0)
    path = leg.get_path_name()
    points = _read_points(leg)

    if command == 'init':
        setattr(sys, _SESSION, None)
        if points != (True, 11, tuple((100.0 * i, 0.0, 0.0) for i in range(11))):
            raise RuntimeError('Start a fresh Play session to initialize the straight route')
        rim = leg.get_editor_property('TrialSocketRim')
        eye = leg.get_editor_property('TrialEyeSphere')
        root = leg.get_editor_property('LegRoot')
        probe_center = root.get_world_transform().transform_location(unreal.Vector(0, 5, 0))
        hits = unreal.SystemLibrary.sphere_overlap_components(
            leg, probe_center, eye.get_unscaled_sphere_radius(), list(options['object_types']), None, [])
        if isinstance(hits, (tuple, list)) and len(hits) == 2 and type(hits[0]) is bool:
            hits = hits[1] if hits[0] else ()
        if hits is None or tuple(hits) != (rim,):
            raise RuntimeError('Socket rim positive control did not identify the stand rim; no movement')
        _, track = prepare_unreal_retraction_track(
            leg, world, body_center_local_cm=(-100.0, 0.0, 0.0), mode='normal',
            section_order=tuple(range(10)), shortening_steps=4, max_waypoints=41, max_joint_bend_degrees=10.0)
        if track.point_count != 11 or track.pose_count != 41 or track.points[-11:] != ((0.0, 0.0, 0.0),) * 11:
            raise RuntimeError('Unexpected stand route')
        preflight = preflight_unreal_blueprint_retraction_track(leg, world, track, 0, reverse=False, **options)
        if preflight.status != 'passed':
            raise RuntimeError(f'Stand preflight refused: {preflight}')
        setattr(sys, _SESSION, (world, leg, path, track, 0))
        print('Stand ready: pose 0/40')
        return

    session = getattr(sys, _SESSION, None)
    setattr(sys, _SESSION, None)  # Stop on any refusal or unexpected readback.
    if session is None or session[:3] != (world, leg, path):
        raise RuntimeError('Initialize the stand in this Play session first')
    track, index = session[3:]
    if points != (True, 11, track.points[index * 11:(index + 1) * 11]):
        raise RuntimeError('Live pose does not match the stand cursor')
    reverse = command == 'out'
    end = 0 if reverse else track.pose_count - 1
    if index != end:
        check = preflight_unreal_blueprint_retraction_track(leg, world, track, index, reverse=reverse, **options)
        if check.status != 'passed':
            raise RuntimeError(f'Stand preflight refused: {check}')
        for _ in range(min(4, abs(end - index))):
            accepted, next_index = step_unreal_blueprint_retraction_track(
                leg, world, track, index, reverse=reverse, **options)
            if not accepted:
                raise RuntimeError(f'Stand held at pose {index}/40; no retry')
            index = next_index
    setattr(sys, _SESSION, (*session[:4], index))
    print(f'Stand pose {index}/40')


if __name__ == '__main__':
    tools_path = str(Path(__file__).resolve().parent)
    sys.path.insert(0, tools_path)
    try:
        run(sys.argv[1] if len(sys.argv) == 2 else '')
    finally:
        sys.path.remove(tools_path)
