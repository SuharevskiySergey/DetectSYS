"""Manual PIE controls for the Leg7 body stand; no automatic playback."""

import math
from pathlib import Path
import re
import runpy
import sys

import unreal as u


BASE = '/Game/BeholderPrototype/PointChain/BodyStand/'
MAP = 'Lvl_BeholderPointChainBodyStand'
LEG = BASE + 'BP_BeholderPointLeg_Leg7.BP_BeholderPointLeg_Leg7_C'
EYE_MAP = 'Lvl_BeholderLeg7EyeStand'
EYE_LEG = BASE + 'BP_BeholderPointLeg_Leg7Eye.BP_BeholderPointLeg_Leg7Eye_C'
INTEGRATION_MAP = 'Lvl_BeholderBodyLeg7Integration'
INTEGRATION_BODY = BASE + 'BP_BeholderBody_Leg7Integration.BP_BeholderBody_Leg7Integration_C'
MESH = BASE + 'SM_BeholderBodyStandQuery.SM_BeholderBodyStandQuery'
SESSION = '_beholder_leg7_visual_session'
POSES = tuple(tuple((float(max(0, 100*i - 25*k)), 0., 0.) for i in range(11)) for k in range(41))


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def run(command):
    from beholder_point_chain_contact_sensor_probe import _transform_signature
    from beholder_point_chain_unreal_track import (
        _directed_preflight_output_values, _owned_sections, _read_points, _step_output_values,
        prototype_obstacle_object_types,
    )

    require(command in ('init', 'in', 'out'), 'Use init, in or out')
    editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
    world = editor.get_game_world()
    map_names = '|'.join(map(re.escape, (MAP, EYE_MAP, INTEGRATION_MAP)))
    match = re.fullmatch(re.escape(BASE) + r'UEDPIE_\d+_(' + map_names + r')\.\1',
                         world.get_path_name()) if world else None
    require(match, 'Start Play on one of the Leg7 body stands first')
    integrated = match.group(1) == INTEGRATION_MAP
    eye_stand = match.group(1) != MAP
    if eye_stand:
        # Unreal keeps imports between PIE sessions. Read both helpers from the
        # same current file without replacing another diagnostic's cached module.
        helpers = runpy.run_path(str(Path(__file__).with_name('beholder_point_chain_body_stand.py')))
        check_stationary_body_shell = helpers['check_stationary_body_shell']
        leg7_geometry = helpers['leg7_geometry']
    else:
        from beholder_point_chain_body_stand import check_stationary_body_shell, leg7_geometry
    session = getattr(sys, SESSION, None)
    if session and session[0] == world and session[1] is None:
        raise RuntimeError('Leg7 controls held after a refusal; inspect the error before restarting Play')
    setattr(sys, SESSION, (world, None))  # Latch HOLD until the whole command is verified.

    cls = u.load_class(None, EYE_LEG if eye_stand else LEG)
    require(cls is not None, 'Missing exact Leg7 class')
    legs = list(u.GameplayStatics.get_all_actors_of_class(world, cls))
    require(len(legs) == 1, 'Expected one Leg7')
    leg = legs[0]
    slot = None
    if integrated:
        body_class = u.load_class(None, INTEGRATION_BODY)
        require(body_class is not None, 'Missing exact integration body class')
        owners = [a for a in u.GameplayStatics.get_all_actors_of_class(world, body_class)
                  if a.get_class() == body_class and a.actor_has_tag(u.Name('BeholderLeg7Integration'))]
        shell_key = 'BodyShell'
    else:
        owners = [a for a in u.GameplayStatics.get_all_actors_of_class(world, u.StaticMeshActor)
                  if a.actor_has_tag(u.Name('BeholderBodyStandQuery'))]
        shell_key = 'static_mesh_component'
    require(len(owners) == 1, 'Expected one tagged query-shell owner')
    owner = owners[0]
    require(leg.get_class() == cls and leg.get_world() == owner.get_world() == world, 'Wrong fixture world or class')
    c = owner.get_editor_property(shell_key)
    if integrated:
        slot = owner.get_editor_property('Leg7')
        require(slot and slot.get_owner() == owner and slot.get_editor_property('child_actor') == leg
                and leg.get_parent_component() == slot, 'Leg7 does not belong to the integration slot')
    keys = ('LegRoot', 'TrialEyeSphere', 'TrialSocketRim', 'HeadMount')
    root, eye, rim, mount = (leg.get_editor_property(k) for k in keys)
    gameplay_eye = leg.get_editor_property('GameplayEyeCollision') if eye_stand else None
    sections = _owned_sections(leg, world)
    require(len(sections) == 10 and all(s.get_editor_property('RuntimeDiameter') == 10 and
            s.get_editor_property('RuntimeMaxLength') == 100 for s in sections), 'Unexpected section inventory')
    cylinders = tuple(s.get_editor_property('Cylinder') for s in sections)
    sensors = tuple(s.get_editor_property('ContactCylinder') for s in sections)
    no_collision = u.CollisionEnabled.NO_COLLISION

    def fixed():
        require(editor.get_game_world() == world and leg.get_world() == owner.get_world() == world
                and c.get_owner() == owner and owner.get_editor_property(shell_key) == c
                and c.get_editor_property('static_mesh').get_path_name() == MESH
                and leg.get_editor_property('BodyQueryShell') == c and _owned_sections(leg, world) == sections
                and tuple(leg.get_editor_property(k) for k in keys) == (root, eye, rim, mount)
                and tuple(s.get_editor_property('Cylinder') for s in sections) == cylinders
                and tuple(s.get_editor_property('ContactCylinder') for s in sections) == sensors
                and rim.get_collision_enabled() == eye.get_collision_enabled() == no_collision
                and leg.call_method('HasBodyStandQueryShell', ()) is True, 'Leg7 fixture or query shell changed')
        if integrated:
            require(owner.get_editor_property('Leg7') == slot and slot.get_owner() == owner
                    and slot.get_editor_property('child_actor') == leg and leg.get_parent_component() == slot,
                    'Integration slot changed')
        if eye_stand:
            require(gameplay_eye and leg.get_editor_property('GameplayEyeCollision') == gameplay_eye
                    and gameplay_eye.get_owner() == leg and gameplay_eye.get_attach_parent() == mount
                    and gameplay_eye.get_collision_enabled() == u.CollisionEnabled.QUERY_ONLY
                    and gameplay_eye.get_collision_object_type() == u.CollisionChannel.ECC_WORLD_DYNAMIC
                    and gameplay_eye.get_collision_response_to_channel(u.CollisionChannel.ECC_VISIBILITY)
                    == u.CollisionResponseType.ECR_BLOCK
                    and abs(gameplay_eye.get_scaled_sphere_radius() - 6.25) < .0001
                    and math.dist(_transform_signature(gameplay_eye.get_world_transform())[0],
                                  _transform_signature(eye.get_world_transform())[0]) < .001,
                    'Gameplay eye no longer matches the query proxy')
        frame = tuple(_transform_signature(o.get_world_transform()) for o in (root, c))
        if integrated:
            frame += (_transform_signature(owner.get_actor_transform()),
                      _transform_signature(slot.get_world_transform()))
        return frame

    def pose():
        return (_read_points(leg), tuple(s.get_editor_property('CurrentLength') for s in sections),
                tuple(o.is_visible() for o in cylinders), tuple(o.get_collision_enabled() for o in sensors),
                tuple(_transform_signature(o.get_world_transform())
                      for o in (*cylinders, mount, eye, *((gameplay_eye,) if eye_stand else ()))))

    frame, snapshot = fixed(), pose()
    if command == 'init':
        if match.group(1) == EYE_MAP:
            require(snapshot[:4] == ((True, 11, POSES[40]), (0,)*10, (False,)*10, (no_collision,)*10),
                    'The eye stand must start seated')
            index = 40
        else:
            require(snapshot[:3] == ((True, 11, POSES[0]), (100,)*10, (True,)*10), 'Initialize only at the straight start')
            index = 0
    else:
        require(session and session[:4] == (world, leg, c, frame), 'Initialize Leg7 in this Play session first')
        index = session[4]
        require(snapshot == session[5], 'Live pose differs from the last verified pose')

    radius = eye.get_unscaled_sphere_radius()
    require(abs(radius - 25.001) < .0001, 'Unexpected eye query radius')
    tf = c.get_world_transform()
    geometry = leg7_geometry(body_scale=.25, leg_scale=.25, eye_leg_local_radius_cm=radius)
    seat = tf.transform_location(u.Vector(*geometry.socket_body_local_cm))
    require(math.dist((seat.x, seat.y, seat.z), frame[0][0]) < .001, 'Leg root is not at the Leg7 rim center')
    outward = u.MathLibrary.quat_rotate_vector(tf.rotation, u.Vector(*geometry.outward_body_local))
    root_outward = u.MathLibrary.quat_rotate_vector(root.get_world_transform().rotation, u.Vector(1, 0, 0))
    require(math.dist((outward.x, outward.y, outward.z), (root_outward.x, root_outward.y, root_outward.z)) < 1e-6,
            'Leg7 root does not face outward')
    probe_args = dict(geometry=geometry, shell_transform=tf, guard=lambda: (fixed(), pose()))
    if eye_stand:
        probe_args['own_eye'] = gameplay_eye
    check_stationary_body_shell(leg, c, **probe_args)

    vectors = [u.Vector(*q) for points in POSES for q in points]
    types = tuple(prototype_obstacle_object_types())
    reverse = command == 'out'
    end = 0 if reverse else 40
    if index != end:
        raw = leg.call_method('PreflightDirectedSocketRetractionTrack', (vectors, index, reverse, list(types), 10.0))
        result = _directed_preflight_output_values(u, raw, vectors, types)
        require(result == (True, 0, -1) and pose() == snapshot and fixed() == frame,
                f'Leg7 preflight not confirmed: {result}')
    if command != 'init':
        for _ in range(min(4, abs(end-index))):
            require(fixed() == frame and _read_points(leg) == (True, 11, POSES[index]), 'Unexpected Leg7 cursor')
            target = index + (-1 if reverse else 1)
            raw = leg.call_method('StepBendCheckedSocketRetractionTrack', (vectors, index, reverse, list(types), 10.0))
            result = _step_output_values(u, raw, vectors, types)
            require(result == (True, target) and fixed() == frame and _read_points(leg) == (True, 11, POSES[target]),
                    f'Leg7 step {index}->{target} not verified: {result}')
            index = target
    final = pose()
    if index == 40:
        require(final[:4] == ((True, 11, POSES[40]), (0,)*10, (False,)*10, (no_collision,)*10),
                'Fully seated Leg7 readback did not match')
        facing = u.MathLibrary.quat_rotate_vector(mount.get_world_transform().rotation, u.Vector(0, 0, 1))
        require(math.dist((facing.x, facing.y, facing.z), (root_outward.x, root_outward.y, root_outward.z)) < 1e-6,
                'Seated Leg7 head does not face outward')
    setattr(sys, SESSION, (world, leg, c, frame, index, final))
    print(f'Leg7 pose {index}/40')


if __name__ == '__main__':
    tools_path = str(Path(__file__).resolve().parent)
    sys.path.insert(0, tools_path)
    try:
        run(sys.argv[1] if len(sys.argv) == 2 else '')
    finally:
        sys.path.remove(tools_path)
