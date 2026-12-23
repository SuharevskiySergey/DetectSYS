"""Isolated stand 7: aim directly at a measured inside face.

Supply tilt, phi and optionally heading (degrees) before check_gait_stands.
Only the runtime copy of the demonstration and its stand are adjusted.
"""
def prepare_fixture(world, host, n, record):
    assert isolated and n == 7 and 'UEDPIE_' in host.get_path_name()
    origin = host.get_actor_location()
    assert host.get_editor_property('MaxStepAngle') == 70.
    host.set_editor_property('MaxStepAngle', phi)
    yaw = globals().get('heading', 0.)
    normal = u.Rotator(pitch=tilt, yaw=yaw).get_up_vector()
    record.update(autonomous=True, phi=phi, tilt=tilt, heading=yaw, normal=normal.to_tuple())
    plates = u.GameplayStatics.get_all_actors_of_class(world, u.StaticMeshActor)
    wall, = [a for a in plates if a.get_actor_location() == origin+u.Vector(136, 0, 40)]
    roof, = [a for a in plates if a.get_actor_location() == origin+u.Vector(0, 0, 217)]
    roof.set_actor_enable_collision(False)
    depth = 154. if tilt < 87 or yaw else 126.
    wall.set_actor_location_and_rotation(origin-normal*(depth+10), u.Rotator(pitch=tilt-90, yaw=yaw), False, True)
    record['depth'] = depth
    goal, = [a for a in u.GameplayStatics.get_all_actors_of_class(world, u.TargetPoint)
             if (a.get_actor_location()-origin).length() < 100]
    assert goal.actor_has_tag('BeholderSurface')
    goal.set_actor_location_and_rotation(origin, u.Rotator(pitch=tilt, yaw=yaw), False, True)
