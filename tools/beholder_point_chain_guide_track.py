"""Sample an outward guide into a full-chain candidate; no scene queries."""
from bisect import bisect_right
import math

from beholder_point_chain_blueprint_track import (
    BlueprintRetractionTrack, SOCKET_ORIGIN, require_track_bend_limit,
)


def build_guide_track(guide, n, length_cap, bend_limit, *, pin_final_span=False,
                      require_increasing_x=True, report_rejection=None):
    def reject(reason, **details):
        if report_rejection is not None:
            report_rejection(reason, details)
        return None

    arc = [0.]
    for a, b in zip(guide, guide[1:]):
        arc.append(arc[-1] + math.dist(a, b))
    total = arc[-1]
    divisions = 4 * (n-1)
    reach = (n-1) * length_cap
    if total > reach:
        return reject('guide_length', guide_cm=total, reach_cm=reach)
    for i, (a, b) in enumerate(zip(arc, arc[1:])):
        if not a < b:
            return reject('guide_arc_not_increasing', segment=i, arc_cm=(a, b))
    tail_start_tick = divisions - 4
    if pin_final_span and tail_start_tick == 0:
        return reject('not_enough_sections_to_pin_approach', point_count=n)

    def sample(tick):
        if tick == 0:
            return SOCKET_ORIGIN
        if tick == divisions:
            return guide[-1]
        if not pin_final_span:
            distance = (total / divisions) * tick
        elif tick == tail_start_tick:
            return guide[-2]  # The terminal pose's penultimate point.
        elif tick < tail_start_tick:
            distance = (arc[-2] / tail_start_tick) * tick
        else:
            f = (tick-tail_start_tick) / 4.
            return tuple(a + (b-a)*f for a, b in zip(guide[-2], guide[-1]))
        i = bisect_right(arc, distance) - 1
        if not 0 <= i < len(guide)-1:
            raise ValueError('Guide samples cannot be resolved at this scale')
        f = (distance - arc[i]) / (arc[i+1] - arc[i])
        return tuple(a + (b-a)*f for a, b in zip(guide[i], guide[i+1]))

    samples = tuple(sample(t) for t in range(divisions+1))
    if require_increasing_x:
        for i, (a, b) in enumerate(zip(samples, samples[1:])):
            if not a[0] < b[0]:
                return reject('samples_x_not_increasing', segment=i, x_cm=(a[0], b[0]))
    if samples[1][1:] != (0., 0.):
        return reject('departure_axis', first_sample_cm=samples[1])
    poses = tuple(tuple(samples[max(0, 4*i-k)] for i in range(n)) for k in range(divisions+1))
    for i, layout in enumerate(poses):
        for j, (a, b) in enumerate(zip(layout, layout[1:])):
            length = math.dist(a, b)
            if length > length_cap:
                return reject('section_length', pose_index=i, section_index=j, length_cm=length, cap_cm=length_cap)
    track = BlueprintRetractionTrack(tuple(p for layout in poses for p in layout), n, len(poses))
    try:
        require_track_bend_limit(track, bend_limit)
    except ValueError as error:
        return reject('bend_guard', limit_degrees=bend_limit, detail=str(error))
    return track
