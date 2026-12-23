"""Isolated stand 7: walk on a measured face before returning to the floor.

Set ceiling_distance for an underside excursion, or include gait_angle_fixture
first and set lateral_distance for travel across the inclined panel.
"""
_place_panel = globals().get('prepare_fixture')


def prepare_fixture(world, host, n, record):
    assert isolated and n == 7 and 'UEDPIE_' in host.get_path_name()
    start = host.get_actor_location()
    goal, = [a for a in u.GameplayStatics.get_all_actors_of_class(world, u.TargetPoint)
             if a.actor_has_tag('BeholderSurface') and (a.get_actor_location()-start).length() < 100]
    if _place_panel:
        _place_panel(world, host, n, record)
        target = start + u.Vector(0, lateral_distance, 0)
    else:
        assert goal.get_actor_up_vector().z < -.999
        target = start + u.Vector(-ceiling_distance, 0, 80)
    goal.set_actor_location(target, False, True)
    record.update(excursion=target.to_tuple(), reached=False, carries=0)


def update_fixture(world, host, n, record, row):
    if row['slot'] < 0:
        record['lastSlot'] = -1
        if len(row['toes']) == 12 and (host.get_actor_location()-u.Vector(*record['excursion'])).length() < .1:
            record['reached'] = True
        return
    if len(row['toes']) != 9:
        return
    # Only count travel while all remaining tripods are on the new plane.
    normal = u.Vector(*record.get('normal', (0, 0, -1)))
    depth = record.get('depth', 207.)
    center = u.Vector(3000, -4200, 2600)
    if any(abs((u.Vector(*p)-center).dot(normal)+depth) > .01 for _, p, _ in row['toes']):
        return
    axis = 1 if _place_panel else 0
    if record.get('lastSlot') != row['slot']:
        record.update(lastSlot=row['slot'], lift=row['pos'][axis], advancing=False)
    if not record['advancing'] and abs(row['pos'][axis]-record['lift']) > 2.:
        record['advancing'] = True
        record['carries'] += 1
