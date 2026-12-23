"""Unexpected loss during motion. Temporary stand geometry in isolated PIE only."""


def prepare_fixture(world, host, number, record):
    global removable
    assert isolated and number in (15, 16, 17) and 'UEDPIE_' in host.get_path_name()
    origin = host.get_actor_location()
    actors = u.GameplayStatics.get_all_actors_of_class(world, u.StaticMeshActor)

    def plate(delta):
        actor, = [a for a in actors if a.get_actor_location() == origin+u.Vector(*delta)]
        assert actor.get_world() == world and 'UEDPIE_' in actor.get_path_name()
        return actor

    if layout == 'air':
        removable = [plate((120,0,-110))]
        return
    if layout == 'cascade':
        removable = [plate((-180,0,-125)),plate((240,0,-115))]
        lower = plate((120,0,142))
        lower.set_actor_location(origin+u.Vector(120,0,-147),False,True)
        # The original goal is at the height of the removed bank. As on
        # stand 17, specify a reachable endpoint above the surviving deck.
        goal, = [a for a in u.GameplayStatics.get_all_actors_of_class(world, u.TargetPoint)
                 if a.get_actor_location()==origin+u.Vector(240,0,0)]
        goal.set_actor_location(origin+u.Vector(240,0,-32),False,True)
        return
    y = 135 if number == 15 else 0
    plate((-180, y, -125)).set_actor_enable_collision(False)
    if number == 16:
        tile = plate((-180, 0, -110))
        tile.set_actor_location(origin+u.Vector(-150,0,-110),False,True)
        tile.set_actor_scale3d(u.Vector(3,5.4,.1))
        bank = plate((240,0,-115))
        bank.set_actor_location(origin+u.Vector(300,0,-115),False,True)
    roof = plate((120, 0, 142))
    if 'weak' in layout:
        roof.static_mesh_component.set_editor_property('component_tags', ['BeholderPierce=0.001'])
    if 'wall' in layout:
        # Repurpose the stand's temporary studio back as a second side wall.
        peer = plate((120,430,0))
        peer.static_mesh_component.set_collision_profile_name('BlockAll')
        peer.static_mesh_component.set_editor_property('component_tags', ['BeholderPierce=3'])
        for wall,side in [(peer,-1),(roof,1)]:
            wall.set_actor_location(origin+u.Vector(120,side*172,85),False,True)
            wall.set_actor_scale3d(u.Vector(8.4,.2,1.8))
    record['hook'] = layout


def update_fixture(world, host, number, record, row):
    if layout not in ('air','cascade') or layout in record:
        return
    if layout == 'air' and (not row['swing'] or row['x']<=3000.5):
        return
    if layout == 'cascade' and (len(row['toes'])!=6 or row['pos'][2]>2599.8):
        return
    assert len(row['toes']) == (9 if layout=='air' else 6)
    for actor in removable:
        actor.set_actor_enable_collision(False)
    record[layout] = row['t']
    record.setdefault('disturbed', row['t'])
