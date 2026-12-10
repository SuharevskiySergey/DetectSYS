"""One manual, read-only Leg7 admission check in an already running integration PIE."""
from pathlib import Path
import re
import runpy
import sys


def run():
    import unreal as u
    from beholder_point_chain_blueprint_track import BlueprintRetractionTrack, SOCKET_ORIGIN
    from beholder_point_chain_unreal_track import _read_points

    adapter = runpy.run_path(str(Path(__file__).with_name('beholder_point_chain_unreal_extension.py')))
    base, name = adapter['BASE'], adapter['INTEGRATION_MAP']
    world = u.get_editor_subsystem(u.UnrealEditorSubsystem).get_game_world()
    if world is None or not re.fullmatch(re.escape(base) + r'UEDPIE_\d+_' + name + r'\.' + name,
                                         world.get_path_name()):
        raise RuntimeError(f'Start Play on {name} before running this check')
    game_state = u.GameplayStatics.get_game_state(world)
    if not game_state or not game_state.has_begun_play():
        raise RuntimeError('Integration Play has not finished starting')
    cls = u.load_class(None, adapter['INTEGRATION_BODY'])
    if cls is None:
        raise RuntimeError('Integration body class is unavailable')
    bodies = tuple(a for a in u.GameplayStatics.get_all_actors_of_class(world, cls)
                   if a.get_class() == cls and a.actor_has_tag(u.Name('BeholderLeg7Integration')))
    if len(bodies) != 1:
        raise RuntimeError('Expected exactly one tagged integration body')
    body = bodies[0]
    slot = body.get_editor_property('Leg7')
    leg = slot.get_editor_property('child_actor') if slot else None
    if (leg is None or body.get_editor_property('Leg7InputCursor') != 40
            or _read_points(leg) != (True, 11, (SOCKET_ORIGIN,)*11)):
        raise RuntimeError('Seat Leg7 with L first; expected all 11 points at the socket and K/L cursor 40')

    # Independent straight control, not a read of Leg7InputTrack and not a bypass.
    points = tuple((float(max(0, 100*i - 25*k)), 0., 0.) for k in range(41) for i in range(11))
    admitted = adapter['preflight_integrated_leg7_input_route'](
        world, body, BlueprintRetractionTrack(points, 11, 41), max_joint_bend_degrees=10.,
    )
    status = 'ADMITTED' if admitted is not None else 'NOT_ADMITTED'
    u.log(f'BEHOLDER_LEG7_INTEGRATION_ADMISSION_ONCE: {status} '
          'control=straight motion_steps=0 route_installed=False')
    return admitted


if __name__ == '__main__':
    folder = str(Path(__file__).resolve().parent)
    sys.path.insert(0, folder)
    try:
        run()
    finally:
        sys.path.remove(folder)
