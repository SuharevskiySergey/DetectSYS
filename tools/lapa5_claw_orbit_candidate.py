"""UNEXECUTED rigid spherical-orbit proposals; no Unreal, I/O or dispatch.

Explicit module axes are required; this is not calibration of the existing rig.
Proposed contacts are geometry targets, NEVER independent mesh readback evidence.
"""

from dataclasses import dataclass
import math

from lapa5_claw_rim_calibration import (
    ClosedRimCalibrationProposal, propose_closed_rim_calibration,
)
from lapa5_eyelid_attachment_plane import _finite, _vector


BONE_ORDER = ("Circle_004", "Circle_003", "Circle_005")


def axes_from_rig_calibration(rows, rig_to_eyelid_rotation):
    """Read historical axisRig entries, rotating DIRECTIONS into eyelid frame.

    Rotation is an explicit row-major proper 3x3 rotation, not a full position
    transform. Supports frames related by rotation/translation/uniform positive
    scale only. Caller must establish that restriction from actual transforms;
    this function cannot detect nonuniform scale omitted by the caller.

    No default identity, implicit Y reflection, axisLocal substitution, z=0
    repair, normalization or sign flip. Historical JSON is not a current rig
    readback. Returned order is explicitly Claw0/1/2 == BONE_ORDER.
    """
    if not isinstance(rows, (tuple, list)) or len(rows) != 3:
        raise ValueError("Exactly three calibration rows required")
    if not isinstance(rig_to_eyelid_rotation, (tuple, list)) or len(rig_to_eyelid_rotation) != 3:
        raise ValueError("Explicit row-major rig-to-eyelid rotation required")
    rotation = tuple(_vector(row, "rotation_row") for row in rig_to_eyelid_rotation)
    for i, row in enumerate(rotation):
        if abs(math.hypot(*row) - 1.0) > 1e-12:
            raise ValueError("Unit rotation rows required")
        for other in rotation[:i]:
            if abs(math.fsum(a*b for a, b in zip(row, other))) > 1e-12:
                raise ValueError("Orthogonal rotation rows required")
    a, b, c = rotation
    cross = (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
    if abs(math.fsum(x*y for x, y in zip(cross, c)) - 1.0) > 1e-12:
        raise ValueError("Proper rotation required; reflections are unsupported")
    by_bone = {}
    for row in rows:
        if not isinstance(row, dict):
            raise ValueError("Calibration row must be a dictionary")
        bone = row.get("bone")
        if not isinstance(bone, str) or bone not in BONE_ORDER or bone in by_bone:
            raise ValueError("Unknown or duplicate claw bone")
        if row.get("motion") != "sphere_center":
            raise ValueError("Sphere-center calibration required")
        raw = row.get("axisRig")
        if not isinstance(raw, dict) or set(raw) != {"x", "y", "z"}:
            raise ValueError("Explicit axisRig x/y/z required")
        axis = _vector(tuple(raw[key] for key in ("x", "y", "z")), "axisRig")
        if abs(math.hypot(*axis) - 1.0) > 1e-12:
            raise ValueError("Unit axisRig required; no automatic normalization")
        transformed = _multiply(rotation, axis)
        if not all(math.isfinite(v) for v in transformed):
            raise ValueError("Nonfinite axis transform")
        by_bone[bone] = transformed
    return tuple(by_bone[bone] for bone in BONE_ORDER)


@dataclass(frozen=True)
class ClawOrbitProposal:
    angles_degrees: tuple
    orbit_axes: tuple
    target_contacts: tuple
    source_to_pose_rotations: tuple
    source_to_pose_translations: tuple
    commanded_closed: bool
    axis_closed_alignments: tuple
    admitted_alignment_tolerance: float


@dataclass(frozen=True)
class ExpectedClawBoneTransforms:
    bone_names: tuple
    bone_to_eyelid_linear_maps: tuple
    bone_origins_eyelid_local: tuple
    space: str = "eyelid_local_affine_not_parent_local"


@dataclass(frozen=True)
class ExpectedParentLocalClawTransforms:
    bone_names: tuple
    parent_names: tuple
    linear_maps: tuple
    translations: tuple
    space: str = "parent_local_affine_not_control_rig_offset"


def expected_parent_local_claws(targets, parent_names, parent_linear_maps,
                                 parent_origins):
    """Convert expected target bone maps relative to explicit TARGET parents.

    Parent maps/origins must use the same eyelid-local frame and target pose as
    targets. This function cannot authenticate hierarchy or snapshot provenance.
    Never substitute current/initial parents if an ancestor also moves.
    Result is an affine local TRANSFORM, not an OffsetTransform delta.
    """
    if not isinstance(targets, ExpectedClawBoneTransforms):
        raise ValueError("Expected eyelid-local target transforms required")
    if targets.space != "eyelid_local_affine_not_parent_local" or targets.bone_names != BONE_ORDER:
        raise ValueError("Unsupported target frame or bone order")
    for values in (parent_names, parent_linear_maps, parent_origins,
                   targets.bone_to_eyelid_linear_maps, targets.bone_origins_eyelid_local):
        if not isinstance(values, (tuple, list)) or len(values) != 3:
            raise ValueError("Three explicitly matched target/parent entries required")
    local_maps, local_origins = [], []
    for bone, parent, pmap, porigin, bmap, borigin in zip(
            BONE_ORDER, parent_names, parent_linear_maps, parent_origins,
            targets.bone_to_eyelid_linear_maps, targets.bone_origins_eyelid_local):
        if not isinstance(parent, str) or not parent.strip() or parent == bone:
            raise ValueError("Explicit distinct parent identity required")
        if (not isinstance(pmap, (tuple, list)) or len(pmap) != 3
                or not isinstance(bmap, (tuple, list)) or len(bmap) != 3):
            raise ValueError("Row-major 3x3 parent and bone maps required")
        p = tuple(_vector(row, "parent_row") for row in pmap)
        b = tuple(_vector(row, "bone_row") for row in bmap)
        po, bo = _vector(porigin, "parent_origin"), _vector(borigin, "bone_origin")
        scale = max(abs(v) for row in p for v in row)
        if scale == 0.0:
            raise ValueError("Nonzero parent linear map required")
        (a, c, d), (e, f, g), (h, i, j) = tuple(tuple(v/scale for v in row) for row in p)
        adj = ((f*j-g*i, d*i-c*j, c*g-d*f),
               (g*h-e*j, a*j-d*h, d*e-a*g),
               (e*i-f*h, c*h-a*i, a*f-c*e))
        det = a*adj[0][0] + c*adj[1][0] + d*adj[2][0]
        if not math.isfinite(det) or abs(det) <= 1e-12:
            raise ValueError("Singular/poorly conditioned parent map")

        def inverse_vector(vector):
            scaled = tuple(v/scale for v in vector)
            if not all(math.isfinite(v) for v in scaled):
                raise ValueError("Nonfinite parent-space arithmetic")
            return tuple(math.fsum(x*y for x, y in zip(row, scaled))/det for row in adj)

        columns = tuple(inverse_vector(tuple(row[k] for row in b)) for k in range(3))
        local = tuple(tuple(columns[k][r] for k in range(3)) for r in range(3))
        relative_origin = tuple(x-y for x, y in zip(bo, po))
        if not all(math.isfinite(v) for v in relative_origin):
            raise ValueError("Nonfinite relative origin")
        origin = inverse_vector(relative_origin)
        if not all(math.isfinite(v) for v in (*origin, *(v for row in local for v in row))):
            raise ValueError("Nonfinite parent-local target")
        # Reconstruction guard for both vector map and origin, not a test run.
        reconstructed = tuple(tuple(math.fsum(p[r][k]*local[k][c] for k in range(3))
                                    for c in range(3)) for r in range(3))
        rebuilt_origin = tuple(x+y for x, y in zip(_multiply(p, origin), po))
        pairs = tuple(zip((v for row in reconstructed for v in row),
                          (v for row in b for v in row))) + tuple(zip(rebuilt_origin, bo))
        if any(not math.isfinite(x) or abs(x-y) > 1e-10*max(1.0, abs(y)) for x, y in pairs):
            raise ValueError("Parent-local reconstruction residual too large")
        local_maps.append(local)
        local_origins.append(origin)
    return ExpectedParentLocalClawTransforms(BONE_ORDER, tuple(parent_names),
                                             tuple(local_maps), tuple(local_origins))


def expected_claw_bone_transforms(orbit, bone_names, initial_linear_maps,
                                  initial_origins):
    """Compose target bone AFFINE maps without rewriting local mesh vertices.

    Initial maps/origins must describe the ORIGINAL closed source geometry used
    by the calibration, not an already retargeted/evaluated pose. These matrices
    include rotation+scale from bone-local to eyelid-local. Output is a candidate
    global-in-eyelid bone transform, NOT parent-local ControlRig pin values.

    Given source point A*x+b and orbit rigid transform R*p+t:
        A_target = R*A, b_target = R*b+t.
    This composes the whole-claw correction exactly once. It does NOT compose
    the separate bone-local geometry-offset proposal as an additional step.
    """
    if not isinstance(orbit, ClawOrbitProposal):
        raise ValueError("Explicit orbit geometry proposal required")
    if not isinstance(bone_names, (tuple, list)) or tuple(bone_names) != BONE_ORDER:
        raise ValueError("Explicit Claw0/1/2 bone order required")
    for values in (initial_linear_maps, initial_origins,
                   orbit.source_to_pose_rotations, orbit.source_to_pose_translations):
        if not isinstance(values, (tuple, list)) or len(values) != 3:
            raise ValueError("Three source/target transform entries required")
    target_maps, target_origins = [], []
    for matrix, origin, rotation, translation in zip(
            initial_linear_maps, initial_origins,
            orbit.source_to_pose_rotations, orbit.source_to_pose_translations):
        if (not isinstance(matrix, (tuple, list)) or len(matrix) != 3
                or not isinstance(rotation, (tuple, list)) or len(rotation) != 3):
            raise ValueError("Row-major 3x3 linear maps required")
        a = tuple(_vector(row, "source_linear_row") for row in matrix)
        r = tuple(_vector(row, "orbit_rotation_row") for row in rotation)
        b, t = _vector(origin, "source_origin"), _vector(translation, "orbit_translation")
        # Refuse a malformed manually constructed orbit object. Arithmetic
        # checks do not authenticate its calibration/provenance or axis choices.
        for i, row in enumerate(r):
            if abs(math.hypot(*row)-1.0) > 1e-10:
                raise ValueError("Unit rotation rows required")
            if any(abs(math.fsum(x*y for x, y in zip(row, other))) > 1e-10
                   for other in r[:i]):
                raise ValueError("Orthogonal rotation rows required")
        x, y, z = r
        cross = (x[1]*y[2]-x[2]*y[1], x[2]*y[0]-x[0]*y[2], x[0]*y[1]-x[1]*y[0])
        if abs(math.fsum(v*w for v, w in zip(cross, z))-1.0) > 1e-10:
            raise ValueError("Proper rotation required")
        scale = max(abs(v) for row in a for v in row)
        if scale == 0.0:
            raise ValueError("Nonzero source bone map required")
        q = tuple(tuple(v/scale for v in row) for row in a)
        x, y, z = q
        det = (x[0]*(y[1]*z[2]-y[2]*z[1])
               - x[1]*(y[0]*z[2]-y[2]*z[0])
               + x[2]*(y[0]*z[1]-y[1]*z[0]))
        if abs(det) <= 1e-12:
            raise ValueError("Singular/poorly conditioned source bone map")
        target = tuple(tuple(math.fsum(r[i][k]*a[k][j] for k in range(3))
                             for j in range(3)) for i in range(3))
        rotated_origin = _multiply(r, b)
        target_origin = tuple(v+w for v, w in zip(rotated_origin, t))
        if not all(math.isfinite(v) for v in (*target_origin, *(v for row in target for v in row))):
            raise ValueError("Nonfinite target bone affine transform")
        target_maps.append(target)
        target_origins.append(target_origin)
    return ExpectedClawBoneTransforms(BONE_ORDER, tuple(target_maps), tuple(target_origins))


def _angles(values):
    if not isinstance(values, (tuple, list)) or len(values) != 3:
        raise ValueError("Three claw angles required")
    result = tuple(_finite(v, "angle_degrees") for v in values)
    if any(v < 0.0 or v > 90.0 for v in result):
        raise ValueError("Claw angle outside 0..90 degrees")
    if sum(v > 0.0 for v in result) == 1:
        raise ValueError("One-open/two-closed pose is excluded")
    return result


def closing_angles(start_angles_degrees, remaining_fraction):
    """Stateless shared closing coefficient: 1=start, 0=all closed.

    Caller owns elapsed time and monotonic scheduling; this does not tick or
    certify velocity/acceleration. No independent per-claw arrival timers.
    """
    start = _angles(start_angles_degrees)
    fraction = _finite(remaining_fraction, "remaining_fraction")
    if not 0.0 <= fraction <= 1.0:
        raise ValueError("Closing fraction must lie in 0..1")
    result = tuple(a*fraction for a in start)
    if fraction > 0.0 and any(a > 0.0 and b == 0.0 for a, b in zip(start, result)):
        raise ValueError("Closing angle underflow; no premature endpoint")
    return _angles(result)


def _multiply(rotation, vector):
    return tuple(math.fsum(a*b for a, b in zip(row, vector)) for row in rotation)


def propose_claw_orbits(calibration, orbit_axes, angles_degrees, *,
                        axis_alignment_tolerance=1e-12):
    """Map original CLOSED claw geometry to a candidate spherical-orbit pose.

    Each axis is a fixed unit vector through sphere center, nominally
    perpendicular to calibrated closed direction. Its SIGN defines opening
    direction. Derive these from actual module calibration, not mesh normals.

    Default perpendicular gate remains strict. A caller may explicitly admit a
    small measured alignment via axis_alignment_tolerance, recorded in output.
    Axes are NEVER projected/normalized/sign-flipped here. General Rodrigues
    rotation preserves sphere radius for ideal unit axes even when not exactly
    perpendicular; a nonzero alignment means a small-circle, not meridian arc.
    The control angle is then NOT exactly the contact's polar opening angle.

    Whole-claw mapping: vertex' = R_i*(vertex + closed_delta_i - O) + O.
    Returned matrices/translations map original closed-frame vertices directly;
    do NOT apply them cumulatively to last frame or double-apply calibration.
    Does not convert transforms into skeletal bone-local coordinates.
    """
    if not isinstance(calibration, ClosedRimCalibrationProposal):
        raise ValueError("Shared closed calibration required")
    checked = propose_closed_rim_calibration(
        calibration.source_contacts, calibration.sphere_center,
        calibration.closed_direction, calibration.target_radius)
    if checked != calibration:
        raise ValueError("Inconsistent closed calibration")
    if not isinstance(orbit_axes, (tuple, list)) or len(orbit_axes) != 3:
        raise ValueError("Three explicit module orbit axes required")
    axes = tuple(_vector(axis, "orbit_axis") for axis in orbit_axes)
    angles = _angles(angles_degrees)
    tolerance = _finite(axis_alignment_tolerance, "axis_alignment_tolerance")
    if not 0.0 <= tolerance <= 1e-3:
        raise ValueError("Axis alignment tolerance must lie in 0..0.001")
    n, origin = checked.closed_direction, checked.sphere_center
    alignments = tuple(math.fsum(a*b for a, b in zip(axis, n)) for axis in axes)
    for axis in axes:
        if abs(math.hypot(*axis) - 1.0) > 1e-12:
            raise ValueError("Unit orbit axis required; no automatic normalization")
    if any(not math.isfinite(value) or abs(value) > tolerance for value in alignments):
        raise ValueError("Axis alignment exceeds the explicitly admitted tolerance")
    rotations, translations, contacts = [], [], []
    relative_pole = tuple(p-o for p, o in zip(checked.target_contact, origin))
    for axis, angle, shift in zip(axes, angles, checked.rigid_translations):
        x, y, z = axis
        radians = math.radians(angle)
        c, s = math.cos(radians), math.sin(radians)
        h = 1.0-c
        rotation = ((c+x*x*h, x*y*h-z*s, x*z*h+y*s),
                    (y*x*h+z*s, c+y*y*h, y*z*h-x*s),
                    (z*x*h-y*s, z*y*h+x*s, c+z*z*h))
        rotated_shift = _multiply(rotation, tuple(d-o for d, o in zip(shift, origin)))
        translation = tuple(a+b for a, b in zip(origin, rotated_shift))
        rotated_pole = _multiply(rotation, relative_pole)
        target = tuple(o+p for o, p in zip(origin, rotated_pole))
        # Exact shared endpoint, not a plane fitted to three nearby pole points.
        if angle == 0.0:
            target = checked.target_contact
        if not all(math.isfinite(v) for v in (*translation, *target,
                                              *(v for row in rotation for v in row))):
            raise ValueError("Nonfinite rigid orbit arithmetic")
        rotations.append(rotation)
        translations.append(translation)
        contacts.append(target)
    return ClawOrbitProposal(angles, axes, tuple(contacts), tuple(rotations),
                             tuple(translations), all(a == 0.0 for a in angles),
                             alignments, tolerance)
