"""Fixed two-candidate fixture for the point-chain detour diagnostic.

This builds only track data. It does not spawn anything, call Unreal, or move
an actor. It is not a runtime obstacle planner.
"""

import math

from beholder_point_chain_blueprint_track import BlueprintRetractionTrack


# Caller-supplied diagnostic parameters, not gameplay defaults.
PLANNER_DIAGNOSTIC_SHORTENING_STEPS = 24
PLANNER_DIAGNOSTIC_ALIGNMENT_STEP_DEGREES = 1.0
PLANNER_DIAGNOSTIC_BLOCKER_LOCAL_CM = (740.0, 70.0, 0.0)
# Untested follow-up: offset the cube away from the initially tilted chain.
# Keep the original coordinates above for reproducing the both-blocked result.
PLANNER_DIAGNOSTIC_OFFSET_BLOCKER_LOCAL_CM = (740.0, 98.0, 0.0)


def planner_diagnostic_start_points():
    """Return a straight, tilted fixture with margin below the 100 cm section limit."""
    tilt = math.radians(6.0)
    return tuple((90.0 * i * math.cos(tilt), 90.0 * i * math.sin(tilt), 0.0)
                 for i in range(11))


def planner_diagnostic_prefixes(candidates):
    """Take only alignment and the first six shortening edges from each generated plan.

    Keep the actual planner waypoints, never the socket approach or seated
    pose. This is a diagnostic of candidate generation and selection, not
    clearance at the socket or evidence of a general obstacle planner.
    """
    primary, alternate = candidates
    prefixes = []
    fixture = planner_diagnostic_start_points()
    for strategy, (plan, track) in zip(("tip_only", "whole_chain"), (primary, alternate)):
        n = track.point_count
        if (plan.alignment != strategy or n != len(fixture) or track.points[:n] != fixture
                or len(plan.steps) != track.pose_count or len(track.points) != n * track.pose_count):
            raise ValueError("Expected the two planner candidates for the tilted fixture")
        first = next((i for i, step in enumerate(plan.steps) if step.phase == "shorten"), None)
        if first is None or any(step.phase != "align" for step in plan.steps[1:first]):
            raise ValueError("Diagnostic requires alignment followed by shortening")
        stop = first + 6
        if stop > len(plan.steps) or any(step.phase != "shorten" for step in plan.steps[first:stop]):
            raise ValueError("Not enough shortening poses before seating")
        points = track.points[:stop * n]
        if any(points[tip][0] <= 600.0 for tip in range(n - 1, len(points), n)):
            raise ValueError("Diagnostic eye path must stay outside the socket approach")
        prefixes.append(BlueprintRetractionTrack(points, n, stop))
    if prefixes[0].points == prefixes[1].points:
        raise ValueError("Diagnostic candidates must diverge")
    return tuple(prefixes)


def prepare_detour_fixture(published_pose):
    """Recreate the diagnostic tracks from the already verified straight pose."""
    count = 11
    start = tuple((100.0 * i, 0.0, 0.0) for i in range(count))
    if tuple(tuple(p) for p in published_pose) != start:
        raise ValueError("Detour fixture requires the exact straight 11-point starting pose")
    goal = tuple((75.0 * i, 0.0, 0.0) for i in range(count))

    def pose(length, angle):
        radians = math.radians(angle)
        return tuple((length * i * math.cos(radians), length * i * math.sin(radians), 0.0)
                     for i in range(count))

    poses = [start]
    poses.extend(pose(99, -0.5 * i) for i in range(1, 13))
    poses.extend(pose(99 - 2 * i, -6) for i in range(1, 13))
    poses.extend(pose(75, -6 + 0.75 * i) for i in range(1, 8))
    poses.append(goal)
    return (
        BlueprintRetractionTrack(start + goal, count, 2),
        BlueprintRetractionTrack(tuple(point for layout in poses for point in layout), count, len(poses)),
    )
