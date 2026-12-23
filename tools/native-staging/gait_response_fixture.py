"""Optional isolated PIE perturbations for check_gait_stands.py."""
def prepare_fixture(world, host, n, record):
    global deck, tile, goal
    origin = host.get_actor_location()
    assert 'UEDPIE_' in host.get_path_name()
    goal, = [a for a in u.GameplayStatics.get_all_actors_of_class(world, u.TargetPoint)
             if (a.get_actor_location()-origin).length() < 2100]
    goal.set_editor_property('tags', [])
    record['autonomous'] = True
    goal.set_actor_rotation(u.Rotator(), False)
    plates = [a for a in u.GameplayStatics.get_all_actors_of_class(world, u.StaticMeshActor)
              if (a.get_actor_location()-origin).length()<1200 and a.get_actor_enable_collision()
              and a.static_mesh_component.get_collision_enabled()!=u.CollisionEnabled.NO_COLLISION]
    if n == 8:
        if 'layout' not in globals():
            goal.set_editor_property('tags', ['BeholderReserve'])
        # Keep the original short span for the single-brace and impulse fixtures.
        far, = [a for a in plates if a.get_actor_location()==origin+u.Vector(935,0,-115)]
        roof, = [a for a in plates if a.get_actor_location()==origin+u.Vector(450,0,142)]
        far.set_actor_location(origin+u.Vector(415,0,-115),False,True)
        roof.set_actor_location(origin+u.Vector(180,0,142),False,True)
        roof.set_actor_scale3d(u.Vector(9.7,4.6,.2))
        goal.set_actor_location(origin+u.Vector(360,0,0),False,True)
        record.update(far=3220,finish=3360)
    if n == 9:
        # This distinct stress case removes TWO supports with a third
        # airborne; it explicitly requests reserve before the injection.
        goal.set_editor_property('tags', ['BeholderAssist','BeholderReserve'])
        tile, = [a for a in plates if a.get_actor_location()==origin+u.Vector(-120,135,-115)]
        lower, = [a for a in plates if a.get_actor_location()==origin+u.Vector(-120,-135,-125)]
        lower.set_actor_scale3d(u.Vector(1.2,5.4,.2))
        lower.set_actor_location(origin+u.Vector(-120,0,-125), False, True)
    if n == 5:
        deck, = plates
        deck.static_mesh_component.set_editor_property('component_tags',['BeholderCarrier'])
        goal.set_actor_location(origin+u.Vector(140,0,0), False, True)
        record['initial'] = deck.get_actor_location().to_tuple()
    if n == 7 and globals().get('rotate_wall'):
        wall, = [a for a in plates if a.get_actor_location().x==origin.x+136]
        wall.set_actor_rotation(u.Rotator(yaw=rotate_wall), False)
        record['wall'] = rotate_wall


def update_fixture(world, host, n, record, row):
    if n == 9 and row['x']>3000.5 and len(row['toes'])==21 and 'removed' not in record:
        tile.set_actor_enable_collision(False)
        record['removed'] = row['pos']
    if n == 8 and len(row['toes'])==21 and row['x']>3001 and 'pushed' not in record:
        if u.BeholderGaitMathLibrary.push_gait_body(host,u.Vector(0,18,0)):
            record['pushed'] = row['t']
    if n == 5:
        import math
        row['deck'] = deck.get_actor_location().to_tuple()
        if row['x']>3001:
            start = record.setdefault('start',row['t'])
            offset = 3*(1-math.cos(2*math.pi*min(1,(row['t']-start)/3)))
            deck.set_actor_location(u.Vector(*record['initial'])+u.Vector(0,offset,0),False,True)
