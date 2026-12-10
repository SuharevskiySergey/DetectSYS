"""Manual and timed editor-prototype retraction. No auto-start or game Tick."""

from dataclasses import dataclass
import math
import time

from beholder_point_chain import _number
from beholder_point_chain_blueprint_track import (
    BlueprintRetractionTrack, MAX_TRACK_POINTS, _interpolate_pose, _joint_bends_fit,
    require_track_bend_limit,
)
from beholder_point_chain_contact_policy import (
    ContactEvidence, SupportState, WithdrawalClearance, decide_contact_response,
)
from beholder_point_chain_unreal_clearance import ClearanceResult
from beholder_point_chain_unreal_track import (
    _read_points, _require_leg_world, advance_one_unreal_track_edge,
    preflight_unreal_blueprint_retraction_track, prepare_unreal_retraction_track,
    select_unreal_retraction_candidate, step_unreal_blueprint_retraction_track,
)


_MAX_BEND_STEP_HALVINGS = 4


class _ManualBlueprintRetractionRun:
    """Own a cursor on the selected track; never schedule steps or switch tracks."""

    def __init__(self, leg, expected_world, track, object_types, max_joint_bend_degrees):
        self._leg = leg
        self._world = expected_world
        self._track = track
        self._object_types = object_types
        self._bend = max_joint_bend_degrees
        self._pose_index = 0
        self._state = "ready"

    @property
    def pose_index(self):
        """Last confirmed index, not a live pose guarantee after a failed readback."""
        return self._pose_index

    @property
    def pose_count(self):
        return self._track.pose_count

    @property
    def valid(self):
        return self._state != "invalid"

    def _begin_operation(self, reverse):
        if type(reverse) is not bool:
            raise ValueError("An explicit boolean direction is required")
        if self._state != "ready":
            raise RuntimeError("Manual run is busy or invalid; inspect the live pose before retrying")
        self._state = "busy"

    def preflight(self, *, reverse):
        """Check the remaining path from the current cursor without moving."""
        self._begin_operation(reverse)
        try:
            result = preflight_unreal_blueprint_retraction_track(
                self._leg, self._world, self._track, self._pose_index, reverse=reverse,
                object_types=self._object_types, max_joint_bend_degrees=self._bend,
            )
            self._state = "ready"
            return result
        finally:
            if self._state == "busy":
                self._state = "invalid"

    def review_contact_withdrawal(self, contact, support, *, recoil_enabled):
        """Return (decision, optional reverse preflight) without moving the leg.

        The caller supplies current contact and support observations. This only
        considers the previously visited prefix, not a newly planned escape.
        Neither load transfer nor stepping is performed or authorized here.
        """
        if self._state != "ready":
            raise RuntimeError("Manual run is busy or invalid; inspect the live pose before continuing")
        clearance = WithdrawalClearance.UNKNOWN
        decision = decide_contact_response(contact, support, clearance, recoil_enabled=recoil_enabled)
        if (contact is not ContactEvidence.EXTERNAL_SECTION or not recoil_enabled
                or support is SupportState.UNKNOWN or self._pose_index == 0):
            return decision, None

        probe = self.preflight(reverse=True)
        if probe.status == "passed":
            clearance = WithdrawalClearance.CLEAR
        elif probe.status == "rejected" and probe.failure_stage == 6:
            clearance = WithdrawalClearance.BLOCKED
        return decide_contact_response(contact, support, clearance, recoil_enabled=recoil_enabled), probe

    def step(self, *, reverse):
        """Offer one neighbor and return (accepted, pose_index)."""
        self._begin_operation(reverse)
        try:
            accepted, index = step_unreal_blueprint_retraction_track(
                self._leg, self._world, self._track, self._pose_index, reverse=reverse,
                object_types=self._object_types, max_joint_bend_degrees=self._bend,
            )
            if accepted:
                self._pose_index = index
            self._state = "ready"
            return accepted, self._pose_index
        finally:
            if self._state == "busy":
                self._state = "invalid"


def open_manual_blueprint_retraction(leg, expected_world, primary_track, alternate_track, *,
                                     object_types, max_joint_bend_degrees):
    """Explicitly preflight prepared tracks, returning (selection, manual run or None).

    Use only with an already-running PIE world. Opening can query obstacles,
    but it never applies a pose. A run begins at index zero of the selected
    track; both forward and reverse steps use that same track and filter.
    """
    types = tuple(object_types)
    limit = _number(max_joint_bend_degrees, "maximum joint bend")
    selection = select_unreal_retraction_candidate(
        leg, expected_world, primary_track, alternate_track,
        object_types=types, max_joint_bend_degrees=limit,
    )
    if selection.selected_track is None:
        return selection, None
    return selection, _ManualBlueprintRetractionRun(
        leg, expected_world, selection.selected_track, types, limit,
    )


@dataclass(frozen=True)
class RetractionProgress:
    status: str
    pose_index: int
    pose_count: int
    step_status: str | None = None
    clearance: object | None = None
    edge_fraction: float = 0.0


class UnrealRetractionRun:
    """An explicitly advanced run for one prepared track and one PIE actor.

    The caller supplies game delta. At most one interpolated pose is applied
    per call. Excess delta across an edge boundary is discarded.
    A terminal run cannot be restarted: re-read the actual pose and replan.
    """

    def __init__(self, leg, world, track, *, seconds_per_pose, object_types,
                 max_joint_bend_degrees, direction="retraction"):
        interval = _number(seconds_per_pose, "seconds per pose")
        bend = _number(max_joint_bend_degrees, "maximum joint bend")
        if interval <= 0.0:
            raise ValueError("Positive waypoint interval required")
        if not 0.0 <= bend <= 180.0:
            raise ValueError("Maximum joint bend must be in [0, 180] degrees")
        if (type(track) is not BlueprintRetractionTrack or type(track.pose_count) is not int
                or type(track.point_count) is not int or track.pose_count < 1 or track.point_count < 2
                or len(track.points) != track.pose_count * track.point_count
                or len(track.points) > MAX_TRACK_POINTS):
            raise ValueError("Valid nonempty Blueprint track required")
        if direction not in ("retraction", "extension", "backtrack"):
            raise ValueError("Expected retraction, extension or backtrack")
        require_track_bend_limit(track, bend)
        self._leg = leg
        self._world = world
        self._track = track
        self._object_types = tuple(object_types)
        self._max_joint_bend_degrees = bend
        self._direction = direction
        self._interval = interval
        self._elapsed = 0.0
        self._points = track.points[:track.point_count]
        self._in_step = False
        self._progress = RetractionProgress(
            "completed" if track.pose_count == 1 else "running", 0, track.pose_count,
        )

    @property
    def progress(self):
        return self._progress

    def cancel(self):
        """Stop scheduling steps; do not move or restore the actor."""
        if self._in_step:
            raise RuntimeError("Cannot cancel a synchronous step while it is in flight")
        p = self._progress
        if p.status == "running":
            self._progress = RetractionProgress("cancelled", p.pose_index, p.pose_count,
                                                edge_fraction=p.edge_fraction)
        return self._progress

    def tick(self, delta_seconds):
        """Call explicitly on the game thread; never install a callback here."""
        if self._in_step:
            raise RuntimeError("Retraction step re-entry")
        p = self._progress
        if p.status != "running":
            return p
        delta = _number(delta_seconds, "game delta")
        if delta < 0.0:
            raise ValueError("Game delta must not be negative")
        if delta == 0.0:
            return p
        remaining = self._interval - self._elapsed
        requested = min(delta, remaining)
        elapsed = self._interval if requested == remaining else self._elapsed + requested
        if elapsed <= self._elapsed:
            return p

        self._in_step = True
        try:
            n = self._track.point_count
            offset = p.pose_index * n
            start = self._track.points[offset:offset + n]
            end = self._track.points[offset + n:offset + 2 * n]
            max_bend = math.radians(self._max_joint_bend_degrees)
            for halves in range(_MAX_BEND_STEP_HALVINGS + 1):
                duration = math.ldexp(requested, -halves)
                boundary = duration == remaining
                elapsed = self._interval if boundary else self._elapsed + duration
                if elapsed <= self._elapsed or (not boundary and elapsed >= self._interval):
                    continue  # No usable floating-point time for this substep.
                fraction = elapsed / self._interval
                if boundary:
                    target = end  # Keep the exact waypoint coordinates.
                else:
                    target = _interpolate_pose(start, end, fraction)
                    if target[-1] == target[-2] and (start[-1] != start[-2] or end[-1] != end[-2]):
                        continue  # Zero length is only allowed at the seated waypoint.
                if _joint_bends_fit(self._points, target, max_bend):
                    break
            else:
                self._progress = RetractionProgress(
                    "stopped", p.pose_index, p.pose_count, "no_admissible_substep",
                    edge_fraction=p.edge_fraction,
                )
                return self._progress
            # A two-pose packet keeps Blueprint's exact comparison against
            # the last published substep and reuses the same clearance gate.
            subtrack = BlueprintRetractionTrack(self._points + target, n, 2)
            step, clearance = advance_one_unreal_track_edge(
                self._leg, self._world, subtrack, 0,
                object_types=self._object_types,
                max_joint_bend_degrees=self._max_joint_bend_degrees,
            )
            if step.status == "advanced":
                if step.pose_index != 1:
                    raise RuntimeError("Unexpected substep index after dispatch")
                self._points = target
                self._elapsed = 0.0 if boundary else elapsed
                index = p.pose_index + int(boundary)
                status = "completed" if index == p.pose_count - 1 else "running"
                confirmed_fraction = 0.0 if boundary else fraction
            else:
                if step.pose_index != 0:
                    raise RuntimeError("Rejected step changed the substep index")
                status = "stopped"
                index, confirmed_fraction = p.pose_index, p.edge_fraction
            self._progress = RetractionProgress(status, index, p.pose_count,
                                                step.status, clearance, confirmed_fraction)
        except Exception:
            # An exception could have happened after SetPoints. Leave the actor
            # as-is and do not treat the old index as an instruction to retry.
            self._progress = RetractionProgress("failed", p.pose_index, p.pose_count,
                                                edge_fraction=p.edge_fraction)
            raise
        finally:
            self._in_step = False
        return self._progress


def prepare_timed_unreal_retraction(leg, expected_world, *, body_center_local_cm,
                                    mode, seconds_per_pose, object_types,
                                    max_joint_bend_degrees, section_order=None,
                                    check_path_clearance=False, **planner_options):
    """Capture the current pose and prepare a run, without applying a waypoint."""
    if type(check_path_clearance) is not bool:
        raise ValueError("check_path_clearance must be boolean")
    if "preflight_object_types" in planner_options:
        raise ValueError("Timed preflight uses the same object types as playback")
    object_types = tuple(object_types)
    _, track = prepare_unreal_retraction_track(
        leg, expected_world, body_center_local_cm=body_center_local_cm,
        mode=mode, section_order=section_order, max_joint_bend_degrees=max_joint_bend_degrees,
        preflight_object_types=object_types if check_path_clearance else None,
        **planner_options,
    )
    return UnrealRetractionRun(leg, expected_world, track,
                               seconds_per_pose=seconds_per_pose, object_types=object_types,
                               max_joint_bend_degrees=max_joint_bend_degrees)


def prepare_timed_unreal_extension(completed_retraction, *, seconds_per_pose):
    """Prepare the reverse of a completed seating path, without issuing motion.

    Refuse a stopped or partially executed retraction. Keep the same leg,
    PIE world and collision filter; clearance must be queried again per step.
    """
    run = completed_retraction
    if (type(run) is not UnrealRetractionRun or run._direction != "retraction"
            or run.progress.status != "completed" or run._track.pose_count < 2):
        raise ValueError("A completed nontrivial retraction is required")

    import unreal

    editor = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)
    _require_leg_world(unreal, editor, run._leg, run._world)
    track = run._track
    count = track.point_count
    seated = track.points[-count:]
    ready, live_count, points = _read_points(run._leg)
    if (ready is not True or type(live_count) is not int or live_count != count
            or points != seated or any(p != (0.0, 0.0, 0.0) for p in seated)):
        raise RuntimeError("Live leg is no longer at the confirmed seated pose")
    mount = run._leg.get_editor_property("HeadMount")
    if mount is None or mount.get_owner() != run._leg:
        raise ValueError("Expected the same leg's head mount")
    outward = unreal.MathLibrary.get_up_vector(mount.get_editor_property("relative_rotation"))
    if not outward.x >= 0.999999:
        raise RuntimeError("Head mount no longer points outward along the socket axis")

    # Reverse the order of poses, not the order of points inside each pose.
    reversed_points = tuple(point for i in range(track.pose_count - 1, -1, -1)
                            for point in track.points[i * count:(i + 1) * count])
    return UnrealRetractionRun(
        run._leg, run._world, BlueprintRetractionTrack(reversed_points, count, track.pose_count),
        seconds_per_pose=seconds_per_pose, object_types=run._object_types,
        max_joint_bend_degrees=run._max_joint_bend_degrees, direction="extension",
    )


def prepare_timed_unreal_backtrack(blocked_run, *, seconds_per_pose):
    """Offer a new return track after a blocked query, without starting it.

    Use only the confirmed prefix of the original path, including the last
    successful partial step. Never reverse an unconfirmed write or auto-retry.
    """
    run = blocked_run
    if type(run) is not UnrealRetractionRun or run._direction not in ("retraction", "extension"):
        raise ValueError("A retraction or extension run is required")
    p = run.progress
    if (p.status != "stopped" or p.step_status != "clearance_not_confirmed"
            or type(p.clearance) is not ClearanceResult or p.clearance.verdict != "blocked"):
        raise ValueError("Return requires a reported obstruction before application")

    track = run._track
    n = track.point_count
    poses = [run._points]
    for i in range(p.pose_index, -1, -1):
        points = track.points[i * n:(i + 1) * n]
        if points != poses[-1]:
            poses.append(points)
    if len(poses) < 2:
        raise ValueError("No confirmed movement to backtrack")

    import unreal

    editor = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)
    _require_leg_world(unreal, editor, run._leg, run._world)
    ready, live_count, points = _read_points(run._leg)
    if ready is not True or type(live_count) is not int or live_count != n or points != poses[0]:
        raise RuntimeError("Live leg differs from the last confirmed pose; no return offered")

    reversed_prefix = BlueprintRetractionTrack(
        tuple(point for pose in poses for point in pose), n, len(poses),
    )
    return UnrealRetractionRun(
        run._leg, run._world, reversed_prefix, seconds_per_pose=seconds_per_pose,
        object_types=run._object_types, max_joint_bend_degrees=run._max_joint_bend_degrees,
        direction="backtrack",
    )


_active_previews = {}


class _SlateRetractionPreview:
    def __init__(self, unreal, editor, run, key, wall_limit):
        self._unreal = unreal
        self._editor = editor
        self._run = run
        self._key = key
        self._started = time.monotonic()
        self._wall_limit = wall_limit
        self._game_time = self._read_game_time()
        self._handle = None
        self._enabled = False
        self.stop_reason = None
        self.error = None
        self.cleanup_error = None

    @property
    def progress(self):
        return self._run.progress

    def _read_game_time(self):
        _require_leg_world(self._unreal, self._editor, self._run._leg, self._run._world)
        return _number(self._unreal.GameplayStatics.get_time_seconds(self._run._world), "PIE game time")

    def _detach(self):
        # Inert even if the editor API refuses unregistration. Retain the
        # handle and registry slot so explicit stop() can retry cleanup.
        self._enabled = False
        if self._handle is not None:
            try:
                self._unreal.unregister_slate_post_tick_callback(self._handle)
            except Exception as exc:
                self.cleanup_error = str(exc)
                return
            self._handle = None
        self.cleanup_error = None
        if _active_previews.get(self._key) is self:
            del _active_previews[self._key]

    def stop(self, reason="cancelled"):
        """Stop this preview only. Never stops PIE or restores a pose."""
        if self.stop_reason is None:
            self.stop_reason = reason
        try:
            self._run.cancel()
        finally:
            self._detach()
        return self.progress

    def _on_slate_tick(self, _slate_delta_seconds):
        if not self._enabled:
            return
        try:
            if time.monotonic() - self._started >= self._wall_limit:
                self.stop("wall_time_limit")
                return
            if self._editor.get_game_world() != self._run._world:
                self.stop("pie_world_changed")
                return
            now = self._read_game_time()
            if now < self._game_time:
                raise RuntimeError("PIE game clock moved backwards")
            if now == self._game_time:
                return  # Slate can tick while PIE is paused.
            delta = now - self._game_time
            self._game_time = now
            progress = self._run.tick(delta)
            if progress.status != "running":
                self.stop(progress.status)
        except Exception as exc:
            self.error = str(exc)
            self.stop("error")


def attach_slate_retraction_preview(run, *, max_wall_seconds):
    """Explicitly attach an already-prepared run to an already-running PIE.

    Call on the editor game thread only when motion is intended. This never
    launches PIE, discovers a leg, or changes a Blueprint. Keep the returned
    handle for progress and stop(); import alone does not attach anything.
    """
    if type(run) is not UnrealRetractionRun or run.progress.status != "running":
        raise ValueError("A prepared, running retraction cursor is required")
    limit = _number(max_wall_seconds, "preview wall-clock limit")
    if limit <= 0.0:
        raise ValueError("Positive preview wall-clock limit required")

    import unreal

    editor = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)
    _require_leg_world(unreal, editor, run._leg, run._world)
    key = (run._world.get_path_name(), run._leg.get_path_name())
    if key in _active_previews:
        raise RuntimeError("This leg already has an attached preview; stop it first")
    preview = _SlateRetractionPreview(unreal, editor, run, key, limit)
    _active_previews[key] = preview
    try:
        preview._handle = unreal.register_slate_post_tick_callback(preview._on_slate_tick)
        if preview._handle is None:
            raise RuntimeError("Slate did not return a callback handle")
        preview._enabled = True
    except Exception:
        preview._detach()
        raise
    return preview
