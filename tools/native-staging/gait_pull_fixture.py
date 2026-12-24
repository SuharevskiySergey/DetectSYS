"""Move the actual stand 7 roof and its destination in the isolated PIE world.

Set rise in cm, optionally wall_heading in degrees. With lose_roof=True the
future ceiling goes away while the first pair is still reaching for the wall.
With block_grip=True a small unpierceable protrusion occupies one upper lane.
Set require_pull=True to require a single set of wall contacts in each direction.
"""


def prepare_fixture(world, host, n, record):
    global canopy
    assert isolated and n == 7 and 'UEDPIE_' in host.get_path_name()
    origin = host.get_actor_location()
    plates = u.GameplayStatics.get_all_actors_of_class(world, u.StaticMeshActor)
    wall, = [a for a in plates if a.get_actor_location() == origin+u.Vector(136, 0, 40)]
    canopy, = [a for a in plates if a.get_actor_location() == origin+u.Vector(0, 0, 217)]
    goal, = [a for a in u.GameplayStatics.get_all_actors_of_class(world, u.TargetPoint)
             if a.actor_has_tag('BeholderSurface') and (a.get_actor_location()-origin).length() < 100]
    heading = globals().get('wall_heading', 0.)
    assert all(a.get_world() == world and 'UEDPIE_' in a.get_path_name() for a in (wall, canopy, goal))
    direction = u.Rotator(yaw=heading).get_forward_vector()
    # Leave enough panel beyond the body at both ends for the full tripod.
    scale = wall.get_actor_scale3d()
    scale.z = max(scale.z, (rise+2*127.)/100.)
    wall.set_actor_scale3d(scale)
    wall.set_actor_location_and_rotation(origin+direction*136+u.Vector(0, 0, rise/2),
                                         u.Rotator(yaw=heading), False, True)
    canopy.set_actor_location(origin+u.Vector(0, 0, rise+137), False, True)
    goal.set_actor_location(origin+u.Vector(0, 0, rise)-direction*12, False, True)
    record.update(rise=rise, wall=heading, depth=126., requirePull=globals().get('require_pull', False))
    if globals().get('block_grip'):
        assert not heading
        block, = [a for a in plates if a.get_actor_location() == origin+u.Vector(-6, 430, 0)]
        assert block.get_world() == world and 'UEDPIE_' in block.get_path_name()
        point = origin+u.Vector(115, -70, rise/2+70)
        block.set_actor_scale3d(u.Vector(.04, .04, .04))
        block.set_actor_location(point, False, True)
        block.static_mesh_component.set_collision_profile_name('BlockAll')
        record['protrusion'] = point.to_tuple()


def update_fixture(world, host, n, record, row):
    if globals().get('lose_roof') and row['swing'] and 'lostRoof' not in record:
        assert len(row['swing']) == 2 and {i for i, _, _ in row['toes']} == {0, 2, 4, 6}
        record['lostRoof'] = row['t']
        canopy.set_actor_enable_collision(False)
