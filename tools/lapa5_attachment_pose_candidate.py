"""UNEXECUTED immutable geometry proposals; no dispatch, Unreal or asset I/O.

Separate entry points distinguish explicit CLOSED from invalid contact geometry.
No failed open proposal is converted to closed; no remembered frame or claw
motion is fabricated. A returned packet is NOT authorization to publish a pose.
"""

from dataclasses import dataclass
import math

from lapa5_eyelid_attachment_plane import _finite, _vector, circle_from_attachments
from lapa5_closure_transition import transition_section
from lapa5_claw_rim_calibration import (
    ClosedRimCalibrationProposal, propose_closed_rim_calibration,
)


@dataclass(frozen=True)
class AttachmentPoseProposal:
    mode: str
    center: tuple
    normal: tuple
    tangent: tuple
    plane_distance: float
    inner_radius: float
    outer_radius: float
    source_contacts: tuple
    # Nonempty means the current installed preview cannot consume this proposal.
    preview_blockers: tuple


def _radii(inner_radius, outer_radius):
    ri = _finite(inner_radius, "inner_radius")
    ro = _finite(outer_radius, "outer_radius")
    if not 0 < ri < ro:
        raise ValueError("Require 0 < inner_radius < outer_radius")
    return ri, ro


def prepare_contact_pose(contacts, center, side_reference, *,
                         allow_tapered=False, inner_radius=26.0, outer_radius=27.0):
    """Derive plane from existing calibrated contacts without radial repair.

    allow_tapered is a development opt-in, not artistic acceptance. All points
    must come from one admitted snapshot/frame; this pure function cannot verify
    that provenance. Sphere tolerance is not exact mesh seam certification.
    """
    if type(allow_tapered) is not bool:
        raise ValueError("allow_tapered must be an explicit bool")
    ri, ro = _radii(inner_radius, outer_radius)
    origin = _vector(center, "center")
    circle = circle_from_attachments(contacts, origin, ro, side_reference)
    d, n = circle.signed_plane_distance, circle.normal
    if not 0 <= d < ro:
        raise ValueError("Only positive closing-side regular contacts supported")
    if n[2] <= -0.9999:
        raise ValueError("Shortest-arc frame singular region; no invented roll")
    # Same shortest-arc +Z -> n convention as regular preview HLSL.
    u = (1 - n[0]*n[0]/(1+n[2]), -n[0]*n[1]/(1+n[2]), -n[0])
    mode = "regular" if d < ri else "tapered"
    if mode == "tapered" and not allow_tapered:
        raise ValueError("Tapered thickness policy not explicitly enabled")
    # Position/frame arithmetic admission only, NOT a diagnostic run or renderer.
    transition_section(origin, n, u, d, 0.0, 0.5, ri, ro)
    blockers = ("Installed preview has no tapered thickness/normal branch",) if mode == "tapered" else ()
    source = tuple(_vector(p, "contact") for p in contacts)
    return AttachmentPoseProposal(mode, origin, n, u, d, ri, ro, source, blockers)


def prepare_closed_pose(calibration, tangent, contacts, *, inner_radius=26.0):
    """Explicit closed command tied to ONE module-calibrated endpoint P0.

    No caller-selected closing normal, center or outer radius: these come from
    the supplied closed calibration, never from a last attack-plane orientation.
    Tangent chooses frame roll only; it cannot change the calibrated endpoint.

    contacts must be actual already-updated landmarks, NOT calibration targets
    substituted for mesh readback. Their provenance/freshness cannot be verified
    by this pure function. It never moves claws or publishes a material pose.
    """
    if not isinstance(calibration, ClosedRimCalibrationProposal):
        raise ValueError("Explicit shared closed-pole calibration required")
    # A frozen dataclass can still be manually constructed with inconsistent
    # derived fields. Re-derive the proposal, without applying any displacement.
    checked = propose_closed_rim_calibration(
        calibration.source_contacts, calibration.sphere_center,
        calibration.closed_direction, calibration.target_radius)
    if checked != calibration:
        raise ValueError("Closed calibration fields disagree with the shared endpoint")
    ri, ro = _radii(inner_radius, checked.target_radius)
    origin, n = checked.sphere_center, checked.closed_direction
    u = _vector(tangent, "tangent")
    section = transition_section(origin, n, u, ro, 0.0, 0.5, ri, ro)
    if not isinstance(contacts, (tuple, list)) or len(contacts) != 3:
        raise ValueError("Three explicit closed contacts required")
    source = tuple(_vector(p, "closed_contact") for p in contacts)
    for point in source:
        residual = math.dist(point, checked.target_contact)
        if not math.isfinite(residual) or residual / ro > 1e-6:
            raise ValueError("Closed contacts do not match calibrated P0; no projection")
    blockers = () if n == (0.0, 0.0, 1.0) else (
        "Installed preview closed branch has fixed +Z pole, not the supplied frame",)
    return AttachmentPoseProposal("closed", origin, n, u, ro, ri, ro, source, blockers)
