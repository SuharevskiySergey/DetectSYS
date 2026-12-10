"""Read the native Z control fixture in PIE without issuing input or movement."""
from pathlib import Path
import re
import sys


BASE = '/Game/BeholderPrototype/PointChain/BodyStand/'
WORLD = r'/Game/ThirdPerson/UEDPIE_\d+_Lvl_ThirdPerson\.Lvl_ThirdPerson'
CLASS = BASE + 'BP_BeholderBody_Leg7ZControl.BP_BeholderBody_Leg7ZControl_C'
TAG = 'Leg7ZControlFixture'
POSES = tuple(tuple((float(max(0, 100*i-25*k)), 0., 0.) for i in range(11)) for k in range(41))


def read():
    import unreal as u
    from beholder_point_chain_contact_sensor_probe import _xyz
    from beholder_point_chain_unreal_track import _read_points

    world = u.get_editor_subsystem(u.UnrealEditorSubsystem).get_game_world()
    if world is None or not re.fullmatch(WORLD, world.get_path_name()):
        raise RuntimeError('Expected Play on Lvl_ThirdPerson')
    state = u.GameplayStatics.get_game_state(world)
    if not state or not state.has_begun_play():
        raise RuntimeError('Play is not ready')
    cls = u.load_class(None, CLASS)
    if cls is None:
        raise RuntimeError('Native Z control Blueprint is unavailable')
    bodies = tuple(a for a in u.GameplayStatics.get_all_actors_of_class(world, cls)
                   if a.get_class() == cls and a.actor_has_tag(u.Name(TAG)))
    if len(bodies) != 1:
        raise RuntimeError(f'Expected one native Z control fixture tagged {TAG}')
    body = bodies[0]
    slot = body.get_editor_property('Leg7')
    shell = body.get_editor_property('BodyShell')
    leg = slot.get_editor_property('child_actor') if slot else None
    if (not leg or not shell or slot.get_owner() != body or leg.get_world() != world
            or leg.get_parent_component() != slot or shell.get_owner() != body
            or leg.get_editor_property('BodyQueryShell') != shell):
        raise RuntimeError('Unexpected native Z fixture binding')
    if tuple(_xyz(p) for p in body.get_editor_property('Leg7InputTrack')) != tuple(p for pose in POSES for p in pose):
        raise RuntimeError('Expected the exact straight control track')
    index = body.get_editor_property('Leg7InputCursor')
    running = body.get_editor_property('Leg7ZRunning')
    if type(index) is not int or not 0 <= index <= 40 or type(running) is not bool:
        raise RuntimeError('Invalid native Z timer state or cursor')
    if _read_points(leg) != (True, 11, POSES[index]):
        raise RuntimeError(f'Published points do not match control-track index {index}')
    return dict(actor=body.get_path_name(), cursor=index, running=running,
                seated=index == 40, at_control_end=index == 0, points_match=True)


if __name__ == '__main__':
    folder = str(Path(__file__).resolve().parent)
    sys.path.insert(0, folder)
    try:
        print(read())
    finally:
        sys.path.remove(folder)
