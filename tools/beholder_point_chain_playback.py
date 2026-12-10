"""Unconnected playback candidate for point-chain legs; no Unreal calls.

The host must query the supplied capsule envelopes in one consistent scene
and apply the same linear endpoint path. No default clearance or actor writes.
"""

from dataclasses import dataclass
import math
from typing import Callable

from beholder_point_chain import OrientedPointChain, _number, propose_oriented_chain
from beholder_point_chain_retraction import RetractionPlan, _angle


@dataclass(frozen=True)
class CapsuleEnvelope:
    start: tuple
    end: tuple
    radius_cm: float
    section_index: int | None  # None means eye; coincident endpoints mean sphere.


@dataclass(frozen=True)
class PlaybackTrack:
    poses: tuple[OrientedPointChain, ...]
    edge_seconds: tuple[float, ...]
    eye_radius_cm: float


@dataclass(frozen=True)
class PlaybackState:
    track: PlaybackTrack
    pose: OrientedPointChain
    edge: int = 0
    elapsed: float = 0.0

    @property
    def complete(self):
        return self.edge == len(self.track.edge_seconds)


@dataclass(frozen=True)
class PlaybackOffer:
    before: PlaybackState
    after: PlaybackState


def begin_playback(plan, *, edge_seconds, eye_radius_cm, reverse=False, observed_start=None):
    """Durations are supplied in playback order, with no assumed speed policy."""
    if type(plan) is not RetractionPlan or not plan.steps or type(reverse) is not bool:
        raise ValueError("Retraction plan and explicit playback direction required")
    poses = plan.extension_poses if reverse else tuple(step.pose for step in plan.steps)
    if any(pose.layout.dimensions != poses[0].layout.dimensions
           or pose.layout.points[0] != poses[0].layout.points[0] for pose in poses):
        raise ValueError("Track changes root or chain dimensions")
    durations = tuple(_number(t, "edge duration") for t in edge_seconds)
    radius = _number(eye_radius_cm, "eye radius")
    if len(durations) != len(poses) - 1 or any(t <= 0 for t in durations) or radius <= 0:
        raise ValueError("One positive duration per edge and a positive eye radius required")
    if observed_start is None:
        observed_start = poses[0]
    elif (type(observed_start) is not OrientedPointChain
          or observed_start.layout.dimensions != poses[0].layout.dimensions
          or observed_start.layout.points != poses[0].layout.points
          or _angle(observed_start.head_mount_frame.axis, poses[0].head_mount_frame.axis) > 1e-10):
        raise ValueError("Observed start must match the initial points and head direction")
    # Reverse from actual retained roll rather than resetting to planned roll.
    return PlaybackState(PlaybackTrack(poses, durations, radius), observed_start)


def _envelopes(before, after, eye_radius):
    for index, (old, new) in enumerate(zip(before.layout.sections, after.layout.sections)):
        if not (old.visible or new.visible):
            continue
        # Every centerline point under linear endpoint motion is within
        # max(endpoint travel) of the old centerline. Inflate by section radius
        # to also enclose the flat-ended cylinder throughout that interval.
        travel = max(math.dist(old.start, new.start), math.dist(old.end, new.end))
        radius = old.diameter_cm * 0.5 + travel
        if not math.isfinite(radius) or radius <= 0.0:
            raise ValueError("Invalid swept section envelope")
        yield CapsuleEnvelope(old.start, old.end, radius, index)
    # The eye center is assumed to coincide with the last point, not an
    # unmodelled rotated attachment offset. A sphere sweeps exactly a capsule.
    yield CapsuleEnvelope(before.head_position, after.head_position, eye_radius, None)


def offer_step(state, observed_pose, delta_seconds, *, is_clear: Callable[[CapsuleEnvelope], bool]):
    """Return one candidate, or None for no progress or any unconfirmed clearance.

    At most one waypoint boundary per call; excess time isn't carried across
    it or banked while blocked. The host must apply/read back before confirming.
    False/unknown clearance never turns into an authorized move.
    """
    if observed_pose != state.pose:
        raise ValueError("Observed pose differs from the last confirmed pose")
    dt = _number(delta_seconds, "delta_seconds")
    if dt < 0.0 or not callable(is_clear):
        raise ValueError("Nonnegative delta and a clearance query are required")
    if state.complete or dt == 0.0:
        return None
    track = state.track
    start, target = track.poses[state.edge:state.edge + 2]
    duration = track.edge_seconds[state.edge]
    boundary = dt >= duration - state.elapsed
    elapsed = duration if boundary else state.elapsed + dt
    if elapsed <= state.elapsed:
        return None
    if boundary:
        # Reach the exact waypoint points, but transport from the actual last
        # frame. In particular, reaching zero must never snap to a stored frame.
        points = target.layout.points
    else:
        alpha = elapsed / duration
        points = tuple(a if a == b else tuple(x * (1.0 - alpha) + y * alpha for x, y in zip(a, b))
                       for a, b in zip(start.layout.points, target.layout.points))
    candidate = propose_oriented_chain(state.pose, points)
    if not candidate.layout.sections[-1].visible and (
        not boundary or candidate.layout.chain_length_cm > 0.0
    ):
        raise ValueError("Last section collapsed before seating")
    for envelope in _envelopes(state.pose, candidate, track.eye_radius_cm):
        if is_clear(envelope) is not True:
            return None
    after = PlaybackState(track, candidate, state.edge + int(boundary), 0.0 if boundary else elapsed)
    return PlaybackOffer(state, after)


def confirm_step(state, offer, observed_pose):
    """Advance only after matching readback; never attempts a partial repair."""
    if type(offer) is not PlaybackOffer or offer.before is not state:
        raise ValueError("Offer doesn't belong to this cursor")
    if observed_pose != offer.after.pose:
        raise ValueError("Applied pose differs from the offered pose; stop playback")
    return offer.after
