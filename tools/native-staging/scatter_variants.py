"""Temporary PIE geometry for the focused scattered-foothold observer."""
import random


def perturb(unreal, actors, seed):
    rng = random.Random(seed)
    changes = []
    spheres = sorted((a for a in actors if a.get_actor_label().startswith("Sphere")
                      and a.get_actor_location().x > 11000), key=lambda a: a.get_actor_label())
    assert len(spheres) == 18
    for actor in spheres:
        assert "UEDPIE_" in actor.get_path_name()
        start = actor.get_actor_location()
        component, = actor.get_components_by_class(unreal.StaticMeshComponent)
        component.set_mobility(unreal.ComponentMobility.MOVABLE)
        delta = [rng.uniform(-bound, bound) for bound in (5., 8., 3.)]
        factor = rng.uniform(.95, 1.05)
        size = actor.get_actor_scale3d() * factor
        end = start + unreal.Vector(*delta)
        actor.set_actor_location(end, False, True)
        actor.set_actor_scale3d(size)
        assert (actor.get_actor_location()-end).length() < .001
        assert (actor.get_actor_scale3d()-size).length() < .001
        changes.append([actor.get_actor_label(), delta, factor])
    return changes


def perturb_rails(unreal, actors, seed):
    """Change spacing, height, width and length of the two descent rails."""
    rng = random.Random(seed)
    changes = []
    for label in ("bp+Pawn14", "bp+Pawn15"):
        actor, = (a for a in actors if a.get_actor_label() == label)
        assert "UEDPIE_" in actor.get_path_name()
        component, = actor.get_components_by_class(unreal.StaticMeshComponent)
        component.set_mobility(unreal.ComponentMobility.MOVABLE)
        delta = [rng.uniform(-bound, bound) for bound in (2., 4., 2.)]
        target = actor.get_actor_location() + unreal.Vector(*delta)
        scale = actor.get_actor_scale3d()
        scale.x *= rng.uniform(.95, 1.05)
        scale.y *= rng.uniform(.996, 1.004)
        actor.set_actor_location(target, False, True)
        actor.set_actor_scale3d(scale)
        assert (actor.get_actor_location()-target).length() < .001
        assert (actor.get_actor_scale3d()-scale).length() < .001
        changes.append([label, delta, [scale.x, scale.y, scale.z]])
    return changes


def remove_ahead(unreal, actors, sample, point):
    """The point comes from a later loaded claw of the unmodified reference run."""
    actor, = [a for a in actors if a.get_actor_label().startswith("Sphere")
              and (a.get_actor_location()-unreal.Vector(*point)).length() < .01]
    assert "UEDPIE_" in actor.get_path_name() and actor.get_actor_enable_collision()
    assert sample["slot"] >= 0 and len(sample["claws"]) == 9
    assert point[0] > sample["pos"][0]+200
    actor.set_actor_enable_collision(False)
    assert not actor.get_actor_enable_collision()
    return dict(time=sample["t"], center=point, slot=sample["slot"], pos=sample["pos"])
