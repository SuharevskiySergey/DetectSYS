"""Explicit outer-rim calibration candidates, not input repair.

Historical radial proposal passed its separately authorized six synthetic tests.
The later shared CLOSED-pole proposal is UNEXECUTED and not covered by them.

No Unreal/file I/O. All inputs/outputs in SAME eyelid-local coordinate frame.
Each displacement must translate the ENTIRE rigid claw, not only its landmark.
"""

from dataclasses import dataclass
import math

from lapa5_eyelid_attachment_plane import (
    AttachmentCircle, _finite, _vector, circle_from_attachments,
)


@dataclass(frozen=True)
class RimCalibrationProposal:
    source_contacts: tuple
    target_contacts: tuple
    rigid_translations: tuple
    source_radii: tuple
    target_radius: float
    circle: AttachmentCircle


@dataclass(frozen=True)
class ClosedRimCalibrationProposal:
    sphere_center: tuple
    closed_direction: tuple
    source_contacts: tuple
    target_contact: tuple
    target_contacts: tuple
    rigid_translations: tuple
    source_radii: tuple
    target_radius: float


@dataclass(frozen=True)
class ClosedBoneOffsetProposal:
    bone_names: tuple
    shared_target: tuple
    eyelid_local_translations: tuple
    bone_local_geometry_offsets: tuple
    bone_to_eyelid_linear_maps: tuple


def propose_closed_bone_offsets(calibration, bone_names, bone_to_eyelid_linear_maps):
    """Convert zero-pose whole-claw displacements into geometry-local offsets.

    Maps are explicit row-major 3x3 matrices, including scale AND rotation,
    mapping bone-local vectors to eyelid-local vectors in the SAME zero pose
    used by calibration.source_contacts. Translation is deliberately excluded
    for vectors. Input map order must match contacts; caller certifies provenance.

    Returned offsets describe moving geometry in its bone frame. They are NOT
    skeletal bone translations, ControlRig offset pins or a replacement for the
    sphere-center pivot. A skeletal implementation still requires a separately
    designed hierarchy/initial-transform/skin-aware adapter.
    """
    if not isinstance(calibration, ClosedRimCalibrationProposal):
        raise ValueError("Shared closed calibration required")
    checked = propose_closed_rim_calibration(
        calibration.source_contacts, calibration.sphere_center,
        calibration.closed_direction, calibration.target_radius)
    if checked != calibration:
        raise ValueError("Inconsistent closed calibration")
    expected = ("Circle_004", "Circle_003", "Circle_005")
    if not isinstance(bone_names, (tuple, list)) or tuple(bone_names) != expected:
        raise ValueError("Explicit Claw0/1/2 bone order required")
    if not isinstance(bone_to_eyelid_linear_maps, (tuple, list)) or len(bone_to_eyelid_linear_maps) != 3:
        raise ValueError("Three bone-to-eyelid linear maps required")
    maps, offsets = [], []
    for matrix, displacement in zip(bone_to_eyelid_linear_maps, checked.rigid_translations):
        if not isinstance(matrix, (tuple, list)) or len(matrix) != 3:
            raise ValueError("Row-major 3x3 matrix required")
        rows = tuple(_vector(row, "linear_map_row") for row in matrix)
        scale = max(abs(v) for row in rows for v in row)
        if scale == 0.0:
            raise ValueError("Nonzero invertible map required")
        scaled = tuple(tuple(v/scale for v in row) for row in rows)
        # Scaled adjugate inverse; preserves supplied map, no axis repair.
        (a, b, c), (d, e, f), (g, h, i) = scaled
        adjugate = ((e*i-f*h, c*h-b*i, b*f-c*e),
                    (f*g-d*i, a*i-c*g, c*d-a*f),
                    (d*h-e*g, b*g-a*h, a*e-b*d))
        determinant = a*adjugate[0][0] + b*adjugate[1][0] + c*adjugate[2][0]
        if not math.isfinite(determinant) or abs(determinant) <= 1e-12:
            raise ValueError("Singular or poorly conditioned scaled map")
        scaled_displacement = tuple(v/scale for v in displacement)
        if not all(math.isfinite(v) for v in scaled_displacement):
            raise ValueError("Nonfinite scaled displacement")
        offset = tuple(math.fsum(x*y for x, y in zip(row, scaled_displacement))
                       / determinant for row in adjugate)
        if not all(math.isfinite(v) for v in offset):
            raise ValueError("Nonfinite bone-local offset")
        reconstructed = tuple(math.fsum(x*y for x, y in zip(row, offset)) for row in rows)
        if any(not math.isfinite(v) for v in reconstructed):
            raise ValueError("Nonfinite reconstructed displacement")
        error = math.dist(reconstructed, displacement)
        if error > 1e-10 * max(1.0, math.hypot(*displacement)):
            raise ValueError("Coordinate conversion residual too large")
        maps.append(rows)
        offsets.append(offset)
    return ClosedBoneOffsetProposal(expected, checked.target_contact,
                                    checked.rigid_translations, tuple(offsets), tuple(maps))


def propose_closed_rim_calibration(source_closed_contacts, sphere_center,
                                   closed_direction, target_radius=27.0):
    """Propose ONE shared P0 for all three claws in their known zero pose.

    The caller must supply closed-pose landmarks in one common frame and the
    explicitly calibrated UNIT direction. It is a fixed module calibration,
    not a per-attack closing-axis control. No +Z default, averaging of contacts,
    plane-from-coincident-points or independent radial projection is used.

    Each shift translates its WHOLE rigid claw. Applying it as a bone-local
    offset requires a separate hierarchy/scale-aware adapter. Reusing a static
    eyelid-local delta each animation frame is NOT a spherical orbit solver.
    Input pose/provenance, shape collisions and uniqueness of kinematic endpoint
    are not certified by this pure proposal. No data is applied or dispatched.
    """
    if not isinstance(source_closed_contacts, (tuple, list)) or len(source_closed_contacts) != 3:
        raise ValueError("Exactly three source closed contacts required")
    center = _vector(sphere_center, "sphere_center")
    direction = _vector(closed_direction, "closed_direction")
    direction_length = math.hypot(*direction)
    if not math.isfinite(direction_length) or abs(direction_length - 1.0) > 1e-12:
        raise ValueError("Explicit unit closed_direction required; no normalization")
    radius = _finite(target_radius, "target_radius")
    if radius <= 0.0:
        raise ValueError("target_radius must be positive")
    source = tuple(_vector(p, "source_closed_contact") for p in source_closed_contacts)
    target = tuple(c + radius*n for c, n in zip(center, direction))
    if not all(math.isfinite(v) for v in target):
        raise ValueError("Closed target arithmetic is nonfinite")
    shifts, lengths = [], []
    for point in source:
        length = math.dist(point, center)
        shift = tuple(t-p for t, p in zip(target, point))
        if not math.isfinite(length) or length == 0.0 or not all(math.isfinite(v) for v in shift):
            raise ValueError("Nonzero source radius and finite displacement required")
        shifts.append(shift)
        lengths.append(length)
    # Deliberately NO circle_from_attachments: this is a commanded closed
    # calibration with a supplied endpoint, not a regular contact-plane pose.
    return ClosedRimCalibrationProposal(center, direction, source, target,
                                        (target, target, target), tuple(shifts),
                                        tuple(lengths), radius)


def propose_outer_rim_calibration(source_contacts, sphere_center, side_reference,
                                  target_radius=27.0):
    """Propose intentional radial retarget + derived circle; NEVER auto-apply.

    Unlike circle_from_attachments (which refuses off-sphere inputs), this
    explicitly CHANGES contact positions as a design proposal. Direction of
    each contact from the center is preserved. Moving all vertices of claw i
    by rigid_translations[i] preserves its shape/orientation, but changes its
    position/orbit calibration. No topology/collision/visual guarantee.

    It is not a final per-frame orbit solver. Host must choose static pose and
    landmarks, calibrate bone-local offsets, then review new motion separately.
    Degenerate/collapsed contact triplets refuse without a last-valid fallback.
    """
    if not isinstance(source_contacts, (tuple, list)) or len(source_contacts) != 3:
        raise ValueError("Exactly three source contacts required")
    center = _vector(sphere_center, "sphere_center")
    radius = _finite(target_radius, "target_radius")
    if radius <= 0.0:
        raise ValueError("target_radius must be positive")
    source = tuple(_vector(point, "source_contact") for point in source_contacts)
    targets, shifts, lengths = [], [], []
    for point in source:
        radial = tuple(p - c for p, c in zip(point, center))
        length = math.hypot(*radial)
        if not math.isfinite(length) or length == 0.0:
            raise ValueError("Nonzero finite center-to-contact vector required")
        target = tuple(c + radius * (v / length) for c, v in zip(center, radial))
        shift = tuple(t - p for t, p in zip(target, point))
        if not all(math.isfinite(v) for v in (*target, *shift)):
            raise ValueError("Calibration output arithmetic is nonfinite")
        targets.append(target)
        shifts.append(shift)
        lengths.append(length)
    # Validate before returning a proposal: no partial application is exposed.
    circle = circle_from_attachments(targets, center, radius, side_reference)
    return RimCalibrationProposal(source, tuple(targets), tuple(shifts),
                                  tuple(lengths), radius, circle)
