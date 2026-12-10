"""Explicit Python console commands for the eye stand and the tagged startup-map Leg7."""
from pathlib import Path
import re
import runpy
import sys

import unreal as u


BASE = '/Game/BeholderPrototype/PointChain/BodyStand/'
MAP = 'Lvl_BeholderLeg7EyeStand'
STARTUP_WORLD = r'/Game/ThirdPerson/UEDPIE_\d+_Lvl_ThirdPerson\.Lvl_ThirdPerson'
SESSION = '_beholder_leg7_route_console_session'
USAGE = ('Use plan <goal-x> <axial-prefix> <offset[,offset...]> <query-limit>, '
         'plan_head <axial-prefix> <offset[,offset...]> <query-limit> [detour-peak], '
         'plan_head_multi <axial-prefix> <offset[,offset...]> <query-limit>, '
         'plan_head_bounds <axial-prefix> <extra-pad> <query-limit>, status, out, return, or in')


def run(*args):
    plans = {'plan': (5,), 'plan_head': (4, 5), 'plan_head_multi': (4,), 'plan_head_bounds': (4,)}
    if not args or args[0] not in (*plans, 'status', 'out', 'return', 'in'):
        raise ValueError(USAGE)
    command = args[0]
    if len(args) not in plans.get(command, (1,)):
        raise ValueError(USAGE)
    world = u.get_editor_subsystem(u.UnrealEditorSubsystem).get_game_world()
    startup = bool(world and re.fullmatch(STARTUP_WORLD, world.get_path_name()))
    saved = getattr(sys, SESSION, None)
    if saved is not None and saved[0] != world:
        delattr(sys, SESSION)
        saved = None
    if not world:
        reason = f'Play is not running. Press Play on {MAP} first.'
    elif not startup and not re.fullmatch(re.escape(BASE) + r'UEDPIE_\d+_' + MAP + r'\.' + MAP,
                                          world.get_path_name()):
        reason = f'Expected Play on {MAP} or Lvl_ThirdPerson; active world: {world.get_path_name()}'
    else:
        reason = None
    if reason:
        if command == 'status':
            print(f'Leg7: {reason}')
            return None
        raise RuntimeError(reason)
    session = saved[1] if saved is not None else None
    if command in plans:
        if startup and command == 'plan':
            raise ValueError('Use a plan_head command on Lvl_ThirdPerson; it requires the placed target contour')
        if session and session.status not in ('seated', 'unavailable'):
            raise RuntimeError(f'Cannot replace the current route: {session.status}')
        axial, offsets, budget = args[2:] if command == 'plan' else args[1:4]
        params = dict(goal_x_cm=float(args[1]) if command == 'plan' else None,
                      axial_prefix_cm=float(axial), max_preflights=int(budget))
        if command == 'plan_head_bounds':
            params.update(lateral_offsets_cm=(), bounds_padding_cm=float(offsets))
        else:
            params['lateral_offsets_cm'] = tuple(map(float, offsets.split(','))) if offsets != '-' else ()
        if command == 'plan_head' and len(args) == 5:
            params['detour_peak_fraction'] = float(args[4])
        if command == 'plan_head_multi':
            params['multi_detour'] = True
        folder = Path(__file__).resolve().parent
        path = str(folder)
        sys.path.insert(0, path)
        try:
            api = runpy.run_path(str(folder / 'beholder_point_chain_unreal_extension.py'))
            cls = u.load_class(None, api['LEG_CLASS'])
            if not cls:
                raise RuntimeError('Missing stand Leg7 class')
            legs = list(u.GameplayStatics.get_all_actors_of_class(world, cls))
            if len(legs) != 1:
                raise RuntimeError('Expected exactly one point-chain Leg7 in the active world')
            if startup:
                body_cls = u.load_class(None, api['INTEGRATION_BODY'])
                if body_cls is None:
                    raise RuntimeError('Missing integration body class')
                bodies = tuple(a for a in u.GameplayStatics.get_all_actors_of_class(world, body_cls)
                               if a.get_class() == body_cls and a.actor_has_tag(u.Name(api['THIRD_PERSON_BODY_TAG'])))
                if len(bodies) != 1:
                    raise RuntimeError('Expected exactly one tagged Leg7 working body on Lvl_ThirdPerson')
                params['integration_body'] = bodies[0]
            session = api['Leg7StandRouteSession'](legs[0], world, **params)
        finally:
            sys.path.remove(path)
        setattr(sys, SESSION, (world, session))
        if session.search_result.status == 'distance_unreachable':
            print('faile distance')
            return 'faile distance'
        result = session.search_result.attempts
    elif command == 'status' and session is None:
        print('Leg7: no route in this Play session')
        return None
    elif session is None:
        raise RuntimeError('Plan a route from the seated pose first')
    elif command == 'out':
        result = session.step_extension()
    elif command == 'return':
        checked = session.request_return()
        result = (checked.status, checked.blueprint_result)
    elif command == 'in':
        if session.status in ('extension_ready', 'extension_blocked', 'extended'):
            print('Leg7: no move. Run return to check the path back before using in.')
            return None
        result = session.step_return()
    else:
        verify = getattr(session, 'verify_status_snapshot', None)
        if verify is None:
            print('Leg7: this route was created with the previous script. Start a new Play session for live status checks.')
            return None
        try:
            verify()
        except (RuntimeError, ValueError) as error:
            print(f'Leg7: live pose not verified; saved route index={session.last_verified_pose_index}. {error}')
            return None
        result = None
    detail = f'accepted={result[0]}, return segment index={result[1]}' if command == 'in' else f'result={result}'
    print(f'Leg7: {session.status}, route index={session.last_verified_pose_index}, {detail}')
    return result


if __name__ == '__main__':
    run(*sys.argv[1:])
