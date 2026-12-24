"""Дополнение check_gait_stands.py: три заранее неизвестные ступени в изолированном PIE."""


def prepare_fixture(world, host, n, record):
    global steps
    assert isolated and n == 6 and 'UEDPIE_' in host.get_path_name()
    start = host.get_actor_location()
    props = u.GameplayStatics.get_all_actors_of_class(world, u.StaticMeshActor)
    steps = []
    record['materials'] = []
    for j, limit in enumerate((850., 1400., 2100.)):
        center = start+u.Vector(300.+145.*j, 0., -103.)
        step, = [a for a in props if (a.get_actor_location()-center).length() < .01]
        assert step.get_world() == world and 'UEDPIE_' in step.get_path_name()
        assert not u.BeholderGaitMathLibrary.knows_support(host, step)
        mesh = step.static_mesh_component
        tags = list(mesh.get_editor_property('component_tags'))
        assert not any(str(t).startswith('BeholderStrengthN=') for t in tags)
        mesh.set_editor_property('component_tags', tags+['BeholderStrengthN=%d' % limit])
        steps.append(step)
        record['materials'].append(dict(limit=limit, peak=0., samples=0, slots=[]))


def update_fixture(world, host, n, record, row):
    import math

    for step, stats in zip(steps, record['materials']):
        center = step.get_actor_location()
        on_step = {}
        for slot, point, force in row['toes']:
            if abs(point[0]-center.x) <= 50.01 and abs(point[2]-center.z-2.) < .01:
                on_step.setdefault(slot, []).append(force)
        # Будущие постановки уже проверены поиском пути. Известным объект
        # становится только при первом реальном касании и остаётся им после ухода.
        known = u.BeholderGaitMathLibrary.knows_support(host, step)
        assert known == (bool(on_step) or 'touch' in stats), (row['t'], center, stats)
        if on_step:
            stats.setdefault('touch', row['t'])
        for slot, forces in on_step.items():
            load = 4900.*math.hypot(*map(sum, zip(*forces)))
            assert load <= stats['limit']+.001, (row['t'], slot, load, stats)
            stats['peak'] = max(stats['peak'], load)
            stats['samples'] += 1
            if slot not in stats['slots']:
                stats['slots'].append(slot)
        if host.actor_has_tag('StandComplete'):
            assert set(stats['slots']) == {0, 2, 4, 6}
            assert stats['peak'] > stats['limit']-.1
