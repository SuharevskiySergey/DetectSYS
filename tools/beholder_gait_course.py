"""Transient gait course. Call build(world, body, scenario) in a running PIE session."""
import unreal as ue


def build(world, body, scenario):
    if world != ue.get_editor_subsystem(ue.UnrealEditorSubsystem).get_game_world() or not world:
        raise ValueError("PIE world required")
    if body.get_world() != world or body.get_editor_property("GaitActive"):
        raise ValueError("Stop the demo before building the course")
    if scenario not in ("stairs", "slope", "rough", "obstacle", "wall"):
        raise ValueError(scenario)
    controller = ue.GameplayStatics.get_player_controller(world, 0)
    cube = ue.load_asset("/Engine/BasicShapes/Cube")
    created = []

    def tip(slot):
        socket = body.get_editor_property(f"Driver{slot}")
        driver = socket.get_editor_property("ChildActor")
        contact, point = driver.call_method("ReadFootContact", ())
        if not contact:
            raise ValueError(f"Missing support {slot}")
        return point

    def block(point, x, length, width, height, pitch=0):
        cls = ue.StaticMeshActor
        before = set(ue.GameplayStatics.get_all_actors_of_class(world, cls))
        ue.SystemLibrary.execute_console_command(world, "summon /Script/Engine.StaticMeshActor", controller)
        actor, = set(ue.GameplayStatics.get_all_actors_of_class(world, cls)) - before
        created.append(actor)
        mesh = actor.static_mesh_component
        mesh.set_mobility(ue.ComponentMobility.MOVABLE)
        mesh.set_static_mesh(cube)
        mesh.set_collision_profile_name("BlockAllDynamic")
        actor.set_actor_rotation(ue.Rotator(pitch=pitch), False)
        actor.set_actor_scale3d(ue.Vector(length, width, height) * .01)
        actor.set_actor_location(point + ue.Vector(x, 0, height*.5), False, True)

    try:
        point = tip(2)
        if scenario == "stairs":
            # Two flat treads along the navigator's 20 cm diagonal-grid spacing.
            stride = 19.999 * 2**-.5
            for i in (1, 2):
                block(point, stride*i, stride, 12, 2*i)
        elif scenario == "slope":
            block(point, 12, 10, 12, 2, 4)
        elif scenario == "rough":
            for slot, rise in ((2, 2), (4, 1), (6, 3)):
                block(tip(slot), 12, 8, 8, rise)
        elif scenario == "obstacle":
            block(point, 6, 2, 2, 6)
        else:
            block(point, 16, 2, 2, 40)
        return created
    except Exception:
        for actor in created:
            actor.destroy_actor()
        raise
