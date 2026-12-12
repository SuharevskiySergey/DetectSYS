"""Attribute one rejected native Z candidate in PIE without applying any pose."""
from beholder_point_chain_contact_sensor_probe import _transform_signature
from beholder_point_chain_blueprint_track import BlueprintRetractionTrack, require_waypoint_bend_limit
from beholder_point_chain_unreal_track import (
    _directed_preflight_output_values, _read_points, _transition_clearance_output_values,
)


WORLD = '/Game/ThirdPerson/UEDPIE_0_Lvl_ThirdPerson.Lvl_ThirdPerson'
TARGET_SUFFIX = 'StaticMeshActor_UAID_10FFE01133901A1D03_1273617163'


def _route_to_clear_endpoint(u, packed, cap, goal, early_y, early_z):
    """Keep the endpoint correction and fade any extra detour out before arrival."""
    knots = ((24, 0.), (28, -.24), (32, -.4), (36, 0.))

    def endpoint_offset(sample):
        for (left, z0), (right, z1) in zip(knots, knots[1:]):
            if left < sample < right:
                alpha = (sample-left)/(right-left)
                return u.Vector(0., 0., cap*(z0+(z1-z0)*alpha))
        return None

    def xyz(p):
        return p.x, p.y, p.z

    guide = [packed[(40-sample)*11+10] for sample in range(41)]
    # Reuse the exact checked vectors rather than recomputing the two anchor
    # offsets through each profile's preceding interpolation interval.
    anchors = {28: goal[7], 32: goal[8]}
    adjusted = []
    for sample, point in enumerate(guide):
        if sample in anchors:
            adjusted.append(anchors[sample])
            continue
        delta = endpoint_offset(sample)
        adjusted.append(point if delta is None else point + delta)

    result = []
    for pose in range(41):
        # Index zero is arrival. Disable the extra detour before the final pose.
        fade = min(1., pose/6.)
        for point in range(11):
            sample = max(0, 4*point-pose)
            if xyz(packed[pose*11+point]) != xyz(guide[sample]):
                raise RuntimeError('Input track does not use the expected shared guide packing')
            weight = fade * max(0., min((sample-12)/12., (36-sample)/12.))
            if weight and (early_y or early_z):
                result.append(adjusted[sample] + u.Vector(0., cap*early_y*weight, cap*early_z*weight))
            else:
                result.append(adjusted[sample])
    return result


def run(*, short_approach=False, endpoint_probe=False, route_probe=False, attribute_best_edge=False):
    import unreal as u

    if ((endpoint_probe or route_probe) and not short_approach) or (endpoint_probe and route_probe):
        raise ValueError('Select at most one probe; either requires the short approach')
    if attribute_best_edge and not route_probe:
        raise ValueError('Edge attribution requires the route probe')

    editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
    world = editor.get_game_world()
    if not world or world.get_path_name() != WORLD:
        raise RuntimeError('Expected the authorized Lvl_ThirdPerson PIE')
    body, = u.GameplayStatics.get_all_actors_with_tag(world, u.Name('Leg7ThirdPersonWorking'))
    leg = body.get_editor_property('Leg7ZLeg')
    target = body.get_editor_property('Leg7ZTarget')
    slot = body.get_editor_property('Leg7')
    if (body.get_class().get_name() != 'BP_BeholderBody_Leg7ZControl_C' or not leg
            or leg != slot.get_editor_property('child_actor') or leg.get_world() != world
            or leg.get_class().get_name() != 'BP_BeholderPointLeg_Leg7EyeSeated_C'
            or not target or target.get_world() != world or not target.get_path_name().endswith(TARGET_SUFFIX)):
        raise RuntimeError('Unexpected working body, leg or target')
    root = leg.get_editor_property('LegRoot')
    rf = root.get_world_transform()
    tf = leg.get_actor_transform()
    target_frame = _transform_signature(target.get_actor_transform())
    start_pose = _read_points(leg)
    if start_pose != (True, 11, ((0., 0., 0.),) * 11):
        raise RuntimeError('Expected the 11-point seated pose')

    def unchanged():
        if (editor.get_game_world() != world or _read_points(leg) != start_pose
                or body.get_editor_property('Leg7ZRunning') or body.get_editor_property('Leg7ZOwnsPose')
                or body.get_editor_property('Leg7ZTarget') != target
                or _transform_signature(root.get_world_transform()) != _transform_signature(rf)
                or _transform_signature(leg.get_actor_transform()) != _transform_signature(tf)
                or _transform_signature(target.get_actor_transform()) != target_frame):
            raise RuntimeError('Working pose or query frame changed')

    unchanged()
    cap = leg.get_editor_property('MaxSectionLength')
    types = list(body.get_editor_property('Leg7InputObjectTypes'))
    if len(types) != 2:
        raise RuntimeError('Unexpected obstacle query types')
    center = rf.inverse_transform_location(target.get_actor_location())
    forward = rf.inverse_transform_direction(target.get_actor_forward_vector())
    # Preset 8: offset -1.2L along local Z; short approach uses it at index 25.
    args = (center, forward, 11, cap, u.Vector(0., 0., -1.2 * cap))
    method = 'BuildLeg7ZApproachCandidate' if short_approach else 'BuildLeg7ZContourCandidate'
    status, packed, index = body.call_method(method, args + (True,) if short_approach else args)
    if status != 0 or index != 40 or len(packed) != 451:
        raise RuntimeError(f'Last candidate did not build: {(status, index, len(packed))}')
    if any(v.x != 0. or v.y != 0. or v.z != 0. for v in packed[-11:]):
        raise RuntimeError('Candidate does not start seated')
    endpoint = None
    if short_approach:
        goal = list(packed[:11])
        tail = goal[-1] - goal[-2]
        if ((goal[-1]-center).length() > 1.e-6 or abs(tail.length()-.5*cap) > 1.e-6
                or (tail*(1./tail.length())-forward).length() > 1.e-6):
            raise RuntimeError('Expected a target-aligned short final section')
        raw = leg.call_method('CheckSocketTransitionClearanceStatus', (goal, goal, types))
        endpoint = _transition_clearance_output_values(u, raw, goal, goal, types)
        unchanged()

    known_rejection = None
    if route_probe:
        if endpoint != (2, 7):
            raise RuntimeError(f'The known eighth-section overlap did not reproduce: {endpoint!r}')
        goal[7] = goal[7] + u.Vector(0., 0., -.24*cap)
        goal[8] = goal[8] + u.Vector(0., 0., -.4*cap)
        raw = leg.call_method('CheckSocketTransitionClearanceStatus', (goal, goal, types))
        clear_goal = _transition_clearance_output_values(u, raw, goal, goal, types)
        unchanged()
        if clear_goal != (1, -2):
            raise RuntimeError(f'The clear endpoint did not reproduce: {clear_goal!r}')

        reports = []
        # Try the endpoint correction alone first, then begin moving below or
        # beside the cube earlier without changing that corrected final pose.
        best = ('early_down_positive_y', .25, -.55)
        profiles = (best,) if attribute_best_edge else (
            ('endpoint_only', 0., 0.), ('early_down', 0., -.45), best,
            ('early_down_negative_y', -.25, -.55),
        )
        for name, y, z in profiles:
            route = _route_to_clear_endpoint(u, packed, cap, goal, y, z)
            mismatch = [j for j, (a, b) in enumerate(zip(route[:11], goal))
                        if (a.x, a.y, a.z) != (b.x, b.y, b.z)]
            if mismatch:
                raise RuntimeError(f'{name}: endpoint differs at points {mismatch!r}')
            if any(v.x != 0. or v.y != 0. or v.z != 0. for v in route[-11:]):
                raise RuntimeError('Route does not begin at the exact seated pose')
            if not all((route[i+j+1]-route[i+j]).length() <= cap
                       for i in range(0, len(route), 11) for j in range(10)):
                if attribute_best_edge:
                    raise RuntimeError('The selected route no longer passes the length check')
                reports.append(dict(profile=name, result='length_refused'))
                continue
            raw = leg.call_method('PreflightDirectedSocketRetractionTrack', (route, index, True, types, 178.))
            reply = _directed_preflight_output_values(u, raw, route, types)
            unchanged()
            if attribute_best_edge:
                if reply != (False, 6, 8):
                    raise RuntimeError(f'The expected overlap on 8->7 did not reproduce: {reply!r}')
                packed, known_rejection = route, reply
                break  # Attribute this one edge below without another preflight.
            if reply != (True, 0, -1) and (reply[0] or reply[1] not in (3, 4, 5, 6)):
                raise RuntimeError(f'Unexpected native preflight result for {name}: {reply!r}')
            reports.append(dict(profile=name, preflight=reply))
            if reply == (True, 0, -1):
                break
        if not attribute_best_edge:
            return dict(endpoint=clear_goal, candidates=reports, applied_steps=0, stayed_seated=True)
    own_eye = leg.get_editor_property('GameplayEyeCollision')

    def hits(local_a, local_b, radius):
        a, b = tf.transform_location(local_a), tf.transform_location(local_b)
        delta = b - a
        length = delta.length()
        radius += .05  # QueryWorldMotionEnvelope padding.
        if length <= .001:
            raw = u.SystemLibrary.sphere_overlap_components(leg, a, radius+length, types, None, [])
        else:
            raw = u.SystemLibrary.capsule_overlap_components_with_orientation(
                leg, (a+b)*.5, radius, radius+.5*length, u.MathLibrary.make_rot_from_z(delta*(1./length)),
                types, None, [],
            )
        if isinstance(raw, u.Array):
            components = raw
        elif isinstance(raw, (tuple, list)) and len(raw) == 2 and type(raw[0]) is bool:
            components = raw[1]
            if raw[0] != bool(len(components)):
                raise RuntimeError('Inconsistent overlap output')
        elif raw is None:
            components = ()
        else:
            raise RuntimeError('Unsupported overlap output')
        if any(not isinstance(c, u.PrimitiveComponent) or c.get_world() != world for c in components):
            raise RuntimeError('Overlap returned an invalid component')
        return tuple(sorted((c.get_owner().get_actor_label(), c.get_path_name())
                            for c in components if c != own_eye))

    if endpoint_probe:
        if endpoint != (2, 7):
            raise RuntimeError(f'The known eighth-section overlap did not reproduce: {endpoint!r}')
        radius = .5 * leg.get_editor_property('RuntimeDiameter') * leg.get_actor_scale3d().x
        blockers = hits(goal[7], goal[8], radius)
        unchanged()
        if not blockers:
            raise RuntimeError('The static eighth-section envelope returned no external component')

        alternatives = []
        # Move only the two endpoints of the blocked section. Root and the
        # entire final section (both endpoints) remain exactly as in the goal.
        for name, direction in (('+Y', (0., 1., 0.)), ('-Y', (0., -1., 0.)),
                                ('+Z', (0., 0., 1.)), ('-Z', (0., 0., -1.))):
            delta = u.Vector(*direction) * (.4 * cap)
            candidate = goal[:]
            candidate[7] = goal[7] + delta * .6
            candidate[8] = goal[8] + delta
            if not all((a-b).length() <= cap for a, b in zip(candidate, candidate[1:])):
                alternatives.append(dict(offset=name, result='length_refused'))
                continue
            xyz = tuple((p.x, p.y, p.z) for p in candidate)
            try:
                require_waypoint_bend_limit(BlueprintRetractionTrack(xyz, 11, 1), 178.)
            except ValueError as exc:
                alternatives.append(dict(offset=name, result='bend_refused', reason=str(exc)))
                continue
            raw = leg.call_method('CheckSocketTransitionClearanceStatus', (candidate, candidate, types))
            reply = _transition_clearance_output_values(u, raw, candidate, candidate, types)
            unchanged()
            if reply[0] == 0:
                raise RuntimeError(f'Static collision query not confirmed for {name}: {reply!r}')
            alternatives.append(dict(offset=name, status_and_part=reply))
        return dict(endpoint_status_and_part=endpoint, endpoint_hits=blockers, alternatives=alternatives,
                    route_preflights=0, applied_steps=0, stayed_seated=True)

    if known_rejection is None:
        raw = leg.call_method('PreflightDirectedSocketRetractionTrack', (packed, index, True, types, 178.))
        known_rejection = _directed_preflight_output_values(u, raw, packed, types)
    passed, stage, edge = known_rejection
    unchanged()
    if passed or stage != 6 or not 1 <= edge <= index:
        raise RuntimeError(f'Expected a stage-6 rejection: {(passed, stage, edge)}')
    starts = list(packed[11*edge:11*(edge+1)])
    ends = list(packed[11*(edge-1):11*edge])
    raw = leg.call_method('CheckSocketTransitionClearanceStatus', (starts, ends, types))
    status, part = _transition_clearance_output_values(u, raw, starts, ends, types)
    if status != 2 or not -1 <= part <= 9:
        raise RuntimeError(f'Expected a named blocked part: {(status, part)}')

    subedge = 'whole_eye'
    if part == -1:
        proxy = leg.get_editor_property('TrialEyeSphere')
        external = hits(starts[-1], ends[-1], proxy.get_scaled_sphere_radius())
    else:
        diameter = leg.get_editor_property('RuntimeDiameter')
        scale = leg.get_actor_scale3d().x
        a, b, c, d = starts[part], starts[part+1], ends[part], ends[part+1]
        mid_a, mid_b = (a+c)*.5, (b+d)*.5

        def section_hits(a0, b0, a1, b1):
            radius = (.5*diameter + max((a1-a0).length(), (b1-b0).length())) * scale
            return hits(a0, b0, radius)

        # Native first queries the whole edge, then requires both halves to clear.
        if not section_hits(a, b, c, d):
            raise RuntimeError('Whole section envelope did not reproduce the overlap')
        subedge = 'first_half'
        external = section_hits(a, b, mid_a, mid_b)
        if not external:
            subedge = 'second_half'
            external = section_hits(mid_a, mid_b, c, d)
    unchanged()
    if not external:
        raise RuntimeError('Blocked envelope returned no named external component')
    report = dict(stage=stage, edge=(edge, edge-1), part=part, subedge=subedge, hits=external,
                  endpoint_status_and_part=endpoint, applied_steps=0, stayed_seated=True)
    if attribute_best_edge:
        indices = (10,) if part == -1 else (part, part+1)

        def points_world(pose):
            return [(p.x, p.y, p.z) for p in (tf.transform_location(pose[j]) for j in indices)]

        report.update(profile=best[0], corrected_endpoint=clear_goal,
                      start_world=points_world(starts), end_world=points_world(ends))
    return report
