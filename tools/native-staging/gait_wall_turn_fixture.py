"""Isolated stand 7: after its round trip request two adjacent wall faces.

Run before check_gait_stands.py with cases=[7]. Reuse the same animal
and navigator through every turn; all changes are local to the PIE copy.
"""


def prepare_fixture(w, host, n, record):
    global dest, origin
    assert isolated and n == 7 and 'UEDPIE_' in host.get_path_name()
    origin = host.get_actor_location()
    dest, = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.TargetPoint)
             if a.actor_has_tag('BeholderSurface') and (a.get_actor_location()-origin).length() < 100]
    actors = u.GameplayStatics.get_all_actors_of_class(w, u.StaticMeshActor)
    front, = [a for a in actors if a.get_actor_location() == origin+u.Vector(136, 0, 40)]
    side, = [a for a in actors if a.get_actor_location() == origin+u.Vector(0, 0, 217)]
    front.set_actor_location(origin+u.Vector(164, 0, 40), False, True)
    side.set_actor_scale3d(u.Vector(5, .2, 5))
    side.set_actor_location(origin+u.Vector(0, 164, 40), False, True)
    dest.set_actor_location_and_rotation(origin, u.Rotator(pitch=90), False, True)
    record.update(turn=[], depth=154.)


def update_fixture(w, host, n, record, row):
    if not host.actor_has_tag('StandComplete') or nav.get_editor_property('Active'):
        return
    slots = sorted({k for k, _, _ in row['toes']})
    assert row['result'] == 2 and row['stance'] and len(slots) == 4
    record['turn'].append(slots)
    step = len(record['turn'])
    if step == 5:
        return
    pitch, yaw = [(90, 0), (90, 90), (90, 0), (0, 0)][step-1]
    dest.set_actor_location_and_rotation(origin, u.Rotator(pitch=pitch, yaw=yaw), False, True)
    nav.call_method('RequestNavigate', (host, dest, 80., 12., .1))
    assert nav.get_editor_property('Active')
