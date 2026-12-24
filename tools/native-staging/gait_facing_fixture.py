"""Optional isolated PIE variations for check_gait_stands.py, stands 19–21.

Prepend this file and set facing_case to mirror, short, api, blocked, rear,
shift or lost. Run each variation in a fresh stand; no editor-level edits.
"""


def prepare_fixture(world, host, number, record):
    global marker
    assert isolated and 'UEDPIE_' in host.get_path_name() and host.get_world() == world
    origin = host.get_actor_location()

    def at(cls, offset):
        actor, = [a for a in u.GameplayStatics.get_all_actors_of_class(world, cls)
                  if a.get_actor_location() == origin+offset]
        assert actor.get_world() == world and 'UEDPIE_' in actor.get_path_name()
        return actor

    record['variation'] = facing_case
    if facing_case in ('mirror', 'short', 'api'):
        goal = at(u.TargetPoint, u.Vector(-320, 0, 0) if number == 20 else u.Vector(0, -320, 0))
        if facing_case == 'mirror':
            offset = u.Vector(0, -320 if number == 20 else 320, 0)
        elif facing_case == 'short':
            assert number == 19
            offset = u.Vector(-120, 0, 0)
        else:
            assert number == 20
            offset = u.Vector(240, 180, 80)
            mode = u.BeholderFacing
            configure = u.BeholderGaitMathLibrary.set_gait_facing
            assert configure(host, mode.FIXED, None)
            assert not configure(host, mode.COMBAT, host)
            assert not configure(host, mode.COMBAT, None)
            assert configure(host, mode.COMBAT, goal)
            assert configure(host, mode.TRAVEL, None)
            assert configure(host, mode.TURN_IN_PLACE, None)
            record['api'] = True
        goal.set_actor_location(origin+offset, False, True)
    elif facing_case == 'blocked':
        assert number == 20
        marker = at(u.StaticMeshActor, u.Vector(-320, 0, 0))
    else:
        assert number == 21 and facing_case in ('rear', 'shift', 'lost')
        marker = at(u.StaticMeshActor, u.Vector(280, 0, 0))
        if facing_case == 'rear':
            marker.set_actor_location(origin+u.Vector(-280, 0, 0), False, True)


def update_fixture(world, host, number, record, row):
    if facing_case == 'api' and row['swing'] and 'guard' not in record:
        assert not u.BeholderGaitMathLibrary.set_gait_facing(host, u.BeholderFacing.FIXED, None)
        record['guard'] = True
    if facing_case == 'blocked' and 'block' not in record and len(row['toes']) == 12 and not row['swing']:
        record['block'] = row['t']
        marker.set_actor_scale3d(u.Vector(.60, .40, .40))
        marker.set_actor_location(host.get_actor_location()+u.Vector(59, 135, -85), False, True)
        marker.static_mesh_component.set_collision_profile_name('BlockAll')
    if (facing_case in ('shift', 'lost') and facing_case not in record
            and row['pos'][1] < -4300 and row['swing']):
        record[facing_case] = row['t']
        if facing_case == 'shift':
            marker.set_actor_location(u.Vector(3280, -4520, 2600), False, True)
        else:
            marker.destroy_actor()
