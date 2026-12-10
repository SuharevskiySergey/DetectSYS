"""UNEXECUTED composition of predicted claw orbits and expected lid geometry.

Planning data ONLY: no mesh readback, material encoding, rig/asset calls or I/O.
This does not call prepare_closed_pose with predicted points as fake evidence.
"""

from dataclasses import dataclass

from lapa5_attachment_pose_candidate import prepare_contact_pose
from lapa5_claw_orbit_candidate import ClawOrbitProposal, propose_claw_orbits
from lapa5_closure_transition import transition_section


@dataclass(frozen=True)
class ExpectedLidGeometry:
    mode: str
    center: tuple
    normal: tuple
    tangent: tuple
    plane_distance: float
    inner_radius: float
    outer_radius: float
    preview_blockers: tuple


@dataclass(frozen=True)
class ClawLidGeometryProposal:
    claws: ClawOrbitProposal
    expected_lid: ExpectedLidGeometry
    shared_closed_pole: tuple
    contact_evidence: str = "predicted_geometry_only_not_mesh_readback"
    dispatch_authorized: bool = False


def propose_claw_lid_geometry(calibration, orbit_axes, angles_degrees,
                              closed_tangent, *, inner_radius=26.0,
                              allow_tapered=False, axis_alignment_tolerance=1e-12):
    """Compute an ALL-or-nothing immutable geometry proposal, not a live pose.

    Angles drive claws; their predicted three contact points then drive the
    open/attack plane. No independently supplied lid Opening/plane/distance.
    Explicit all-zero endpoint uses fixed calibration P0, not last attack normal.

    Actual rigid/mesh transfer and contact readback MUST precede any claim that
    real claws match these targets. Atomic math return != atomic rig/GPU update.
    Failure raises before returning any combined proposal; no fallback is applied.
    """
    if type(allow_tapered) is not bool:
        raise ValueError("allow_tapered must be an explicit bool")
    claws = propose_claw_orbits(
        calibration, orbit_axes, angles_degrees,
        axis_alignment_tolerance=axis_alignment_tolerance)
    # Validate supplied closed frame even while open; it is module calibration,
    # not an arbitrary closing-axis change scheduled for the final frame.
    endpoint = transition_section(
        calibration.sphere_center, calibration.closed_direction, closed_tangent,
        calibration.target_radius, 0.0, 0.5, inner_radius, calibration.target_radius)
    if endpoint.mode != "closed_endpoint":
        raise ValueError("Closed endpoint geometry unavailable")
    if claws.commanded_closed:
        # Predicted geometry only. Do NOT use this as a substitute for the
        # actual-contact check in prepare_closed_pose(calibration,...,readback).
        blockers = () if calibration.closed_direction == (0.0, 0.0, 1.0) else (
            "Installed preview closed branch has fixed +Z pole",)
        lid = ExpectedLidGeometry(
            "closed", calibration.sphere_center, calibration.closed_direction,
            tuple(closed_tangent), calibration.target_radius, float(inner_radius),
            calibration.target_radius, blockers)
    else:
        # Use fixed calibrated closed hemisphere to orient the point-derived
        # plane. Bad/degenerate predicted triplets still refuse; don't auto-close.
        contact_pose = prepare_contact_pose(
            claws.target_contacts, calibration.sphere_center,
            calibration.closed_direction, allow_tapered=allow_tapered,
            inner_radius=inner_radius, outer_radius=calibration.target_radius)
        lid = ExpectedLidGeometry(
            contact_pose.mode, contact_pose.center, contact_pose.normal,
            contact_pose.tangent, contact_pose.plane_distance,
            contact_pose.inner_radius, contact_pose.outer_radius,
            contact_pose.preview_blockers)
    return ClawLidGeometryProposal(claws, lid, calibration.target_contact)
