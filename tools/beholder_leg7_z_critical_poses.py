"""Incremental directed roadmap for fixed-root Leg7 Z. No pose is applied here."""
from collections import deque
from dataclasses import dataclass
import math

from beholder_leg7_z_contour_candidate import NATIVE_Z_PREFLIGHT_POINTS
from beholder_point_chain import _number, _vector
from beholder_point_chain_blueprint_track import (
    BlueprintRetractionTrack, MAX_CANDIDATE_POSES, SOCKET_ORIGIN,
)


@dataclass(frozen=True)
class ZCriticalSearchResult:
    status: str
    route: BlueprintRetractionTrack | None = None
    static_checks: int = 0
    transition_checks: int = 0
    route_checks: int = 0


def _pose(raw):
    return tuple(_vector(p, 'chain point') for p in raw)


def _valid_pose(pose, n, cap):
    return (len(pose) == n and pose[0] == SOCKET_ORIGIN
            and (pose[-1] != pose[-2] or pose == (SOCKET_ORIGIN,)*n)
            and all(math.dist(a, b) <= cap for a, b in zip(pose, pose[1:])))


def _interior(a, b, steps):
    for i in range(1, steps):
        alpha = i/steps
        yield tuple(p if p == q else tuple(x+(y-x)*alpha for x, y in zip(p, q))
                    for p, q in zip(a, b))


def select_z_critical_poses(tracks, *, point_count, limit=12):
    """Propose interior poses from different guides, not just one path family."""
    if type(limit) is not int or not 1 <= limit <= 24 or type(point_count) is not int or point_count < 2:
        raise ValueError('Invalid critical pose budget')
    tracks = tuple(tracks)
    if len(tracks) > 48:
        raise ValueError('Too many source tracks')
    n = point_count
    if any(not isinstance(t, BlueprintRetractionTrack) or t.point_count != n
           or not 2 <= t.pose_count <= MAX_CANDIDATE_POSES
           or len(t.points) != n*t.pose_count or len(t.points) > NATIVE_Z_PREFLIGHT_POINTS for t in tracks):
        raise ValueError('Invalid source track')
    result = {}
    for fraction in (.5, .25, .75, .125, .875):
        for track in tracks:
            i = round(fraction*(track.pose_count-1))
            if 0 < i < track.pose_count-1:
                pose = _pose(track.points[i*n:(i+1)*n])
                if pose != (SOCKET_ORIGIN,)*n:
                    result[pose] = None
                    if len(result) == limit:
                        return tuple(result)
    return tuple(result)


class ZCriticalPoseSearch:
    """Grow a directed graph backward from valid goals, on one scene snapshot.

    Call advance() at most once per frame. Callbacks are read-only and must
    return actual bools. check_pose checks the whole chain at rest, and
    check_transition(a,b) checks lengths, bends and full swept clearance of a
    linear move *from a to b*, even if a is not the current live pose.
    preflight(track, last, True) verifies the assembled route from the real
    live pose. A changed scene_is_current() invalidates the entire search.
    """

    def __init__(self, *, current_points, goal_poses, critical_poses, target_center_cm,
                 target_forward, section_limit_cm, check_pose, check_transition,
                 preflight, scene_is_current, max_critical=12, max_transitions=80,
                 steps_per_transition=3):
        if (type(max_critical) is not int or not 1 <= max_critical <= 24
                or type(max_transitions) is not int or not 1 <= max_transitions <= 256
                or type(steps_per_transition) is not int or not 1 <= steps_per_transition <= 12
                or not all(map(callable, (check_pose, check_transition, preflight, scene_is_current)))):
            raise ValueError('Expected bounded search and read-only callbacks')
        live = _pose(current_points)
        n = len(live)
        cap = _number(section_limit_cm, 'section limit')
        axis = _vector(target_forward, 'target axis')
        center = _vector(target_center_cm, 'target center')
        reach = (n-1)*cap
        if (not 2 <= n <= 256 or cap <= 0. or not math.isfinite(reach)
                or not _valid_pose(live, n, cap) or abs(math.hypot(*axis)-1.) > 1.e-9):
            raise ValueError('Invalid live geometry or target direction')
        if not isinstance(goal_poses, (tuple, list)) or len(goal_poses) > 12:
            raise ValueError('Expected up to 12 goal configurations')
        if not isinstance(critical_poses, (tuple, list)) or len(critical_poses) > max_critical:
            raise ValueError('Critical-pose budget exceeded')
        self._live, self._n, self._cap = live, n, cap
        self._check_pose, self._check_edge = check_pose, check_transition
        self._preflight, self._current = preflight, scene_is_current
        self._max_transitions, self._steps = max_transitions, steps_per_transition
        self._max_segments = (min(MAX_CANDIDATE_POSES, NATIVE_Z_PREFLIGHT_POINTS//n)-1)//self._steps
        self._static_checks = self._transition_checks = self._route_checks = 0
        self._finished = None
        self._pending = None
        if math.dist(SOCKET_ORIGIN, center) > reach:
            self._finish('distance_unreachable')
            return
        goals = {}
        for raw in goal_poses:
            pose = _pose(raw)
            if not _valid_pose(pose, n, cap) or pose[-1] != center or pose[-1] == pose[-2]:
                continue
            tail = tuple(b-a for a, b in zip(pose[-2], pose[-1]))
            if math.dist(tuple(v/math.hypot(*tail) for v in tail), axis) <= 1.e-9:
                goals[pose] = None
        critical = {}
        for raw in critical_poses:
            pose = _pose(raw)
            if pose != live and pose not in goals and pose != (SOCKET_ORIGIN,)*n and _valid_pose(pose, n, cap):
                critical[pose] = None
        self._inspect = deque((*((pose, True) for pose in goals), *((pose, False) for pose in critical)))
        self._goals, self._portals, self._edges, self._toward_goal, self._depth = [], [], deque(), {}, {}
        self._scheduled = False
        if not goals:
            self._finish('no_goal_configuration')

    def _finish(self, status, route=None):
        self._finished = ZCriticalSearchResult(status, route, self._static_checks,
                                               self._transition_checks, self._route_checks)
        return self._finished

    def _running(self):
        return ZCriticalSearchResult('searching', None, self._static_checks,
                                     self._transition_checks, self._route_checks)

    @staticmethod
    def _call(callback, *args):
        result = callback(*args)
        if type(result) is not bool:
            raise ValueError('Checks must return an explicit boolean')
        return result

    def _queue_entry(self, dest):
        if self._depth[dest] < self._max_segments:
            self._edges.append((self._live, dest))
        if self._depth[dest]+1 < self._max_segments:
            self._edges.extend((source, dest) for source in self._portals if source not in self._toward_goal)

    def _pack(self, entry):
        path = [self._live, entry]
        while self._toward_goal[path[-1]] is not None:
            path.append(self._toward_goal[path[-1]])
        frames = [path[-1]]
        for goal_side, live_side in zip(reversed(path[1:]), reversed(path[:-1])):
            frames.extend(_interior(goal_side, live_side, self._steps))
            frames.append(live_side)
        if not all(_valid_pose(p, self._n, self._cap) for p in frames):
            return None
        return BlueprintRetractionTrack(tuple(p for frame in frames for p in frame), self._n, len(frames))

    def advance(self):
        """Perform at most one static check, directed edge check or live preflight."""
        if self._finished is not None:
            return self._finished
        if not self._call(self._current):
            return self._finish('scene_changed')
        if self._pending is not None:
            track = self._pending
            self._route_checks += 1
            accepted = self._call(self._preflight, track, track.pose_count-1, True)
            if not self._call(self._current):
                return self._finish('scene_changed')
            return self._finish('confirmed', track) if accepted else self._finish('live_preflight_refused')
        if self._inspect:
            pose, is_goal = self._inspect.popleft()
            self._static_checks += 1
            clear = self._call(self._check_pose, pose)
            if not self._call(self._current):
                return self._finish('scene_changed')
            if clear:
                if is_goal and pose == self._live:
                    return self._finish('already_at_target')
                (self._goals if is_goal else self._portals).append(pose)
            return self._running()
        if not self._scheduled:
            self._scheduled = True
            if not self._goals:
                return self._finish('no_clear_goal')
            for goal in self._goals:
                self._toward_goal[goal] = None
                self._depth[goal] = 0
                if self._max_segments:
                    self._edges.append((self._live, goal))
            if self._max_segments > 1:
                for goal in self._goals:
                    self._edges.extend((source, goal) for source in self._portals)
        while self._edges:
            source, dest = self._edges.popleft()
            if source in self._toward_goal:
                continue
            if self._transition_checks >= self._max_transitions:
                return self._finish('transition_budget_exhausted')
            self._transition_checks += 1
            clear = self._call(self._check_edge, source, dest)
            if not self._call(self._current):
                return self._finish('scene_changed')
            if clear:
                if source == self._live:
                    self._pending = self._pack(dest)
                else:
                    self._toward_goal[source] = dest
                    self._depth[source] = self._depth[dest]+1
                    self._queue_entry(source)
            return self._running()
        return self._finish('unconfirmed')
