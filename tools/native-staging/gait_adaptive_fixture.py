"""Run after gait_response_fixture.py, before check_gait_stands.py in isolated PIE."""
base_prepare = prepare_fixture
base_update = update_fixture


def prepare_fixture(world, host, n, record):
    global platforms, bank
    base_prepare(world, host, n, record)
    origin = host.get_actor_location()
    record['layout'] = layout
    actors = u.GameplayStatics.get_all_actors_of_class(world, u.StaticMeshActor)

    def plate(y):
        actor = next(a for a in actors if a.get_actor_location() == origin+u.Vector(-300,424,0))
        assert 'UEDPIE_' in actor.get_path_name()
        actor.set_actor_location(origin+u.Vector(180,y,60), False, True)
        actor.set_actor_scale3d(u.Vector(9.7,.2,2.4))
        actor.static_mesh_component.set_collision_profile_name('BlockAll')
        actor.set_actor_enable_collision(True)
        return actor

    if n == 8:
        if layout in ('collapse', 'impact'):
            # These fixtures inject a shock or remove every floor contact.
            goal.set_editor_property('tags', ['BeholderReserve'])
        roof, = [a for a in actors if a.get_actor_location()==origin+u.Vector(180,0,142)]
        if layout == 'floor':
            # Fully walkable ground under a grippable roof, even with
            # assistance enabled. No overhead motion should be necessary.
            bank, = [a for a in actors if a.get_actor_location()==origin+u.Vector(-85,0,-115)]
            far, = [a for a in actors if a.get_actor_location()==origin+u.Vector(415,0,-115)]
            far.set_actor_enable_collision(False)
            bank.set_actor_scale3d(u.Vector(14,5.4,.2))
            goal.set_editor_property('tags', ['BeholderAssist'])
            record.pop('far')
        if layout=='short':
            far, = [a for a in actors if a.get_actor_location()==origin+u.Vector(415,0,-115)]
            far.set_actor_location(origin+u.Vector(379,0,-115),False,True)
            record['far']=3184
        if layout in ('chasm','collapse'):
            bank, = [a for a in actors if a.get_actor_location()==origin+u.Vector(-85,0,-115)]
            far, = [a for a in actors if a.get_actor_location()==origin+u.Vector(415,0,-115)]
            reach = 500 if layout=='chasm' else 285
            far.set_actor_location(origin+u.Vector(reach+195,0,-115),False,True)
            goal.set_actor_location(origin+u.Vector(reach+160,0,0),False,True)
            roof.set_actor_scale3d(u.Vector(14,4.6,.2))
            record.update(finish=3000+reach+160,far=3000+reach)
        if layout in ('mixed','half','wall'):
            roof.set_actor_scale3d(u.Vector(9.7,1.8,.2))
            roof.set_actor_location(origin+u.Vector(180,-109,142),False,True)
        if layout in ('single','triple'):
            roof.set_actor_scale3d(u.Vector(6.0,1.8,.2))
            roof.set_actor_location(origin+u.Vector(310,-109,142),False,True)
        if layout in ('mixed','wall','triple'):
            side = plate(172)
            side.static_mesh_component.set_editor_property('component_tags',['BeholderPierce=3'])
        if layout == 'wall':
            roof.set_actor_enable_collision(False)
    if n == 5:
        platforms = [deck]
        deck.set_actor_location(origin+u.Vector(70,0,-115),False,True)
        if layout=='drop':
            goal.set_actor_location(origin+u.Vector(140,0,-15),False,True)
            under=plate(0)
            under.set_actor_scale3d(u.Vector(12,5.4,.2))
            under.set_actor_location(origin+u.Vector(70,0,-130),False,True)
            return
        if layout == 'split':
            second = plate(145)
            second.static_mesh_component.set_editor_property('component_tags',['BeholderCarrier'])
            for j, a in enumerate([deck,second]):
                a.set_actor_scale3d(u.Vector(10,2.6,.2))
                a.set_actor_location(origin+u.Vector(70,(-135 if not j else 135),-115),False,True)
            platforms.append(second)
        record['bases'] = [a.get_actor_location().to_tuple() for a in platforms]


def update_fixture(world, host, n, record, row):
    if layout=='drop' and n==5:
        if (len(row['toes'])==12 and row['cur']==0 and 'drop' not in record
                and host.get_editor_property('GaitActive') and nav.get_editor_property('Active')):
            record['drop']=row['t']
            deck.set_actor_enable_collision(False)
        return
    if n != 5:
        if n==8 and layout=='impact':
            if row['x']>3000.01 and 'pushed' not in record:
                if u.BeholderGaitMathLibrary.push_gait_body(host,u.Vector(0,60,0)):
                    record['pushed']=row['t']
            return
        if n == 8 and layout in ('mixed','wall','half','chasm','collapse','short','single','triple'):
            if layout=='collapse' and len(row['toes'])==24 and 'crash' not in record:
                bank.set_actor_enable_collision(False)
                record['crash']=row['t']
            return
        return base_update(world, host, n, record, row)
    import math
    row['frames'] = [(a.get_actor_location().to_tuple(),a.get_actor_rotation().yaw) for a in platforms]
    if row['x'] > 3001:
        start = record.setdefault('start',row['t'])
        t = min(1,(row['t']-start)/4)
        wave = .5*(1-math.cos(2*math.pi*t))
        for j,a in enumerate(platforms):
            k = wave if j == 0 else -wave
            delta = u.Vector(0,3*k,(2 if layout=='split' else 9)*k)
            yaw = (1 if layout=='split' else 3)*k
            a.set_actor_location_and_rotation(u.Vector(*record['bases'][j])+delta,
                                              u.Rotator(yaw=yaw),False,True)
