"""Isolated variants of the stand 9 catch. Supply layout before check_gait_stands.py."""


def prepare_fixture(world, host, n, record):
    assert n == 9 and 'UEDPIE_' in host.get_path_name()
    origin = host.get_actor_location()
    actors = u.GameplayStatics.get_all_actors_of_class(world, u.StaticMeshActor)

    def plate(delta):
        actor, = [a for a in actors if a.get_actor_location() == origin+u.Vector(*delta)]
        assert actor.get_world() == world and 'UEDPIE_' in actor.get_path_name()
        return actor

    roof = plate((180,0,142))
    if 'bare' in layout:
        roof.set_actor_enable_collision(False)
    if 'weak' in layout:
        roof.static_mesh_component.set_editor_property('component_tags', ['BeholderPierce=0.001'])
    if 'deep' in layout or 'far' in layout:
        plate((-120,-135,-125)).set_actor_enable_collision(False)
    if 'far' in layout:
        # The left floor disappears beyond the normal replant radius.
        # The right strip and the front bank still carry three feet.
        for y,z in ((-135,-110),(135,-115)):
            strip = plate((-120,y,z))
            strip.set_actor_location(origin+u.Vector(-60,y,z),False,True)
            strip.set_actor_scale3d(u.Vector(2.4,2.7,.1 if y<0 else .2))
        bank = plate((180,0,-115))
        bank.set_actor_location(origin+u.Vector(300,0,-115),False,True)
        goal, = [a for a in u.GameplayStatics.get_all_actors_of_class(world,u.TargetPoint)
                 if a.get_actor_location() == origin+u.Vector(120,0,0)]
        goal.set_actor_location(origin+u.Vector(240,0,0),False,True)
        record['finish'] = 3240
    record['layout'] = layout
