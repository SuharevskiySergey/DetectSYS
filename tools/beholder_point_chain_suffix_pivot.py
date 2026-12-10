"""Model-only rigid suffix translation for a straight, free-end test fixture."""

from dataclasses import dataclass
import math

from beholder_point_chain import _number, _vector


@dataclass(frozen=True)
class SuffixPivotPose:
    points: tuple
    suffix_delta_cm: tuple
    joint_bends_deg: tuple  # (point index, bend angle)
    max_length_residual_cm: float


@dataclass(frozen=True)
class SuffixPivotCylinderSample:
    angle_deg: float
    section_index: int
    center_local_cm: tuple
    world_aligned_yaw_delta_deg: float


@dataclass(frozen=True)
class NominalSuffixSourceReview:
    contact_exit_angle_deg: float
    final_gap_cm: float
    minimum_axial_slack_cm: float


@dataclass(frozen=True)
class SuffixSweepCell:
    part: int | str
    angle_interval_deg: tuple
    minimum: tuple
    maximum: tuple


def build_suffix_pivot_sweep_bounds(*, points, pivot_index, angle_deg, length_limits_cm,
                                    joint_bend_limits_deg, length_roundoff_cm, fixture_suffix_free,
                                    section_radii_cm, head_min_from_tip, head_max_from_tip,
                                    padding_cm, subdivisions, max_cells, include_fixed_prefix=False):
    """Cover the entire ideal pivot with local AABBs, retaining the source section.

    Radii must bound the flat-ended modeled sections. The caller supplies an
    AABB of the head query shape relative to the tip in the starting chain axes;
    it must still enclose that shape under pure translation. No runtime shape
    provenance, overlap reconciliation, or permission is implied.
    """
    if type(include_fixed_prefix) is not bool:
        raise ValueError("Expected explicit boolean prefix policy")
    if type(subdivisions) is not int or not 1 <= subdivisions <= 16:
        raise ValueError("Supply one to sixteen sweep subdivisions")
    if type(max_cells) is not int or not 1 <= max_cells <= 256:
        raise ValueError("Supply an explicit sweep budget up to 256 cells")
    angle = _number(angle_deg, "pivot angle")
    padding = _number(padding_cm, "model padding")
    if angle <= 0 or padding <= 0:
        raise ValueError("Expected positive sweep angle and model padding")
    evaluate_suffix_pivot(
        points=points, pivot_index=pivot_index, angle_deg=angle, length_limits_cm=length_limits_cm,
        joint_bend_limits_deg=joint_bend_limits_deg, length_roundoff_cm=length_roundoff_cm,
        fixture_suffix_free=fixture_suffix_free,
    )
    start = tuple(_vector(p, "fixture point") for p in points)
    first_part = 0 if include_fixed_prefix else pivot_index
    if subdivisions * (len(start) - first_part) > max_cells:
        raise ValueError("Sweep exceeds the explicit cell budget")
    if not isinstance(section_radii_cm, (list, tuple)) or len(section_radii_cm) != len(start) - 1:
        raise ValueError("Supply a bounding radius for every section")
    radii = tuple(_number(r, "section bounding radius") for r in section_radii_cm)
    if min(radii) <= 0:
        raise ValueError("Expected positive section bounding radii")
    head_lo = _vector(head_min_from_tip, "head minimum offset")
    head_hi = _vector(head_max_from_tip, "head maximum offset")
    if any(a >= b for a, b in zip(head_lo, head_hi)):
        raise ValueError("Expected a nondegenerate whole-head bound")

    pivot, joint = start[pivot_index:pivot_index + 2]
    length = joint[0] - pivot[0]
    cells = []

    def append(part, interval, lo, hi):
        lo = tuple(math.nextafter(v - padding, -math.inf) for v in lo)
        hi = tuple(math.nextafter(v + padding, math.inf) for v in hi)
        if not all(map(math.isfinite, lo + hi)) or any(a >= b for a, b in zip(lo, hi)):
            raise ValueError("Unrepresentable sweep bounds")
        cells.append(SuffixSweepCell(part, interval, lo, hi))

    for j in range(subdivisions):
        interval = (angle * (j / subdivisions), angle * ((j + 1) / subdivisions))
        low_angle, high_angle = map(math.radians, interval)
        dx_min = -2 * length * math.sin(high_angle / 2)**2
        dx_max = -2 * length * math.sin(low_angle / 2)**2
        dy_min, dy_max = length * math.sin(low_angle), length * math.sin(high_angle)
        for i in range(first_part, pivot_index):
            x, y, z = start[i]
            r = radii[i]
            append(i, interval, (x, y - r, z - r), (start[i + 1][0], y + r, z + r))
        # Full finite cylinder: bound its moving axis first, then add the
        # maximal projection of its radial disk over this angular interval.
        r = radii[pivot_index]
        rx, ry = r * math.sin(high_angle), r * math.cos(low_angle)
        x, y, z = pivot
        append(pivot_index, interval, (x - rx, y - ry, z - r),
               (joint[0] + dx_max + rx, y + dy_max + ry, z + r))
        for i in range(pivot_index + 1, len(start) - 1):
            x, y, z = start[i]
            r = radii[i]
            append(i, interval, (x + dx_min, y + dy_min - r, z - r),
                   (start[i + 1][0] + dx_max, y + dy_max + r, z + r))
        x, y, z = start[-1]
        append("head", interval, (x + dx_min + head_lo[0], y + dy_min + head_lo[1], z + head_lo[2]),
               (x + dx_max + head_hi[0], y + dy_max + head_hi[1], z + head_hi[2]))
    return tuple(cells)


def review_nominal_suffix_source(*, points, pivot_index, angle_deg, length_limits_cm,
                                 joint_bend_limits_deg, length_roundoff_cm, fixture_suffix_free,
                                 source_radius_cm, box_min, box_max, model_guard_cm):
    """Continuous translated cylinder/centered box model, not a Chaos proof.

    The source is the first distal section, not the rotating section. Within
    the admitted axial span the intersection factors into a fixed X interval
    and transverse slices. At each Z, a centered disk slice translates away
    from the center of a symmetric Y interval, so overlap length cannot grow.
    """
    pose = evaluate_suffix_pivot(
        points=points, pivot_index=pivot_index, angle_deg=angle_deg, length_limits_cm=length_limits_cm,
        joint_bend_limits_deg=joint_bend_limits_deg, length_roundoff_cm=length_roundoff_cm,
        fixture_suffix_free=fixture_suffix_free,
    )
    radius = _number(source_radius_cm, "nominal source radius")
    guard = _number(model_guard_cm, "model guard")
    lo, hi = _vector(box_min, "box min"), _vector(box_max, "box max")
    if radius <= 0 or guard <= 0 or any(a >= b for a, b in zip(lo, hi)):
        raise ValueError("Expected positive radius, guard and box extents")
    source_start = _vector(points[pivot_index + 1], "source start")
    source_end = _vector(points[pivot_index + 2], "source end")
    if any(source_start[i] - lo[i] != hi[i] - source_start[i] for i in (1, 2)):
        raise ValueError("Nominal box must be centered on the initial transverse axes")
    dx, dy, _ = pose.suffix_delta_cm
    # The X shift is nonpositive and nonincreasing; these are the worst
    # cases for the left and right ends respectively over the full pivot.
    axial_slack = min(lo[0] - source_start[0], source_end[0] + dx - hi[0])
    if not math.isfinite(axial_slack) or axial_slack <= guard:
        raise ValueError("Box not strictly inside the source axial span throughout the pivot")
    contact_delta = _number(radius + (hi[1] - source_start[1]), "contact displacement")
    gap = _number(dy - contact_delta, "final projected gap")
    if gap <= guard:
        raise ValueError("Final nominal source gap does not strictly exceed the model guard")
    pivot_length = source_start[0] - _vector(points[pivot_index], "pivot")[0]
    ratio = contact_delta / pivot_length
    if not 0 < ratio < 1:
        raise ValueError("Unrepresentable nominal contact boundary")
    return NominalSuffixSourceReview(math.degrees(math.asin(ratio)), gap, axial_slack)


def plan_suffix_pivot_cylinder_queries(*, angles_deg, points, pivot_index, length_limits_cm,
                                      joint_bend_limits_deg, length_roundoff_cm, fixture_suffix_free):
    """Bounded frozen query poses for the pivot section and its next two sections.

    A later adapter must verify the world-aligned root, actual sensor frames
    and registered lengths. The yaw is relative to each initial sensor frame,
    not a replacement for its rotation. This plan never queries or moves UE.
    """
    if not isinstance(angles_deg, (tuple, list)) or not 2 <= len(angles_deg) <= 4:
        raise ValueError("Supply two to four frozen angles")
    angles = tuple(_number(a, "frozen angle") for a in angles_deg)
    if angles[0] != 0 or any(a >= b for a, b in zip(angles, angles[1:])):
        raise ValueError("Frozen angles must start at zero and strictly increase")
    samples = []
    for angle in angles:
        pose = evaluate_suffix_pivot(
            points=points, pivot_index=pivot_index, angle_deg=angle, length_limits_cm=length_limits_cm,
            joint_bend_limits_deg=joint_bend_limits_deg, length_roundoff_cm=length_roundoff_cm,
            fixture_suffix_free=fixture_suffix_free,
        )
        if pivot_index + 3 >= len(pose.points):
            raise ValueError("Expected two sections distal to the pivot section")
        for index in range(pivot_index, pivot_index + 3):
            center = tuple(a * .5 + b * .5 for a, b in zip(pose.points[index], pose.points[index + 1]))
            samples.append(SuffixPivotCylinderSample(angle, index, center, angle if index == pivot_index else 0.0))
    return tuple(samples)


def evaluate_suffix_pivot(*, points, pivot_index, angle_deg, length_limits_cm,
                          joint_bend_limits_deg, length_roundoff_cm, fixture_suffix_free):
    """Evaluate a sample of the ideal +X to +Y pivot, not a motion request.

    The prefix through the pivot is fixed. The suffix after it translates
    rigidly; only the bridging section rotates. Its length and all other
    section lengths are constant analytically for the entire pivot. The
    supplied roundoff budget checks sample encoding, not physical clearance.
    """
    if fixture_suffix_free is not True:
        raise ValueError("An explicitly free test-fixture suffix is required")
    if not isinstance(points, (tuple, list)) or not 4 <= len(points) <= 256:
        raise ValueError("Expected a bounded chain with two adjacent pivot joints")
    start = tuple(_vector(p, "fixture point") for p in points)
    if type(pivot_index) is not int or not 1 <= pivot_index <= len(start) - 3:
        raise ValueError("Pivot must have a fixed predecessor and a translating successor joint")
    if (any(p[1:] != start[0][1:] for p in start)
            or any(a[0] >= b[0] for a, b in zip(start, start[1:]))):
        raise ValueError("Only an initially straight +X fixture is supported")

    if not isinstance(length_limits_cm, (tuple, list)) or len(length_limits_cm) != len(start) - 1:
        raise ValueError("Supply a length limit for every section")
    lengths = tuple(_number(b[0] - a[0], "section length") for a, b in zip(start, start[1:]))
    caps = tuple(_number(v, "section length limit") for v in length_limits_cm)
    if any(not 0 < length <= cap for length, cap in zip(lengths, caps)):
        raise ValueError("Starting section exceeds its length limit")

    angle = _number(angle_deg, "pivot angle")
    tolerance = _number(length_roundoff_cm, "length roundoff budget")
    if not 0 <= angle <= 90 or not 0 <= tolerance < min(lengths):
        raise ValueError("Invalid pivot angle or length roundoff budget")
    if not isinstance(joint_bend_limits_deg, (list, tuple)) or len(joint_bend_limits_deg) != 2:
        raise ValueError("Supply both adjacent joint bend limits in pivot order")
    bend_caps = tuple(_number(v, "joint bend limit") for v in joint_bend_limits_deg)
    if any(not 0 <= angle <= cap <= 180 for cap in bend_caps):
        raise ValueError("Pivot exceeds an adjacent joint bend limit")

    theta = math.radians(angle)
    length = lengths[pivot_index]
    dx = -2 * length * math.sin(theta / 2)**2
    dy = length * math.sin(theta)
    if angle > 0 and dy <= 0:
        raise ValueError("Nonzero pivot displacement is not representable")
    pivot = start[pivot_index]
    end = start[:pivot_index + 1] + tuple(
        _vector((x + dx, y + dy, z), "translated point") for x, y, z in start[pivot_index + 1:]
    )
    if angle > 0 and end[pivot_index + 1][1] <= pivot[1]:
        raise ValueError("Nonzero pivot was lost at the supplied coordinates")
    encoded_lengths = tuple(math.dist(a, b) for a, b in zip(end, end[1:]))
    residual = max(abs(v - expected) for v, expected in zip(encoded_lengths, lengths))
    if min(encoded_lengths) <= 0 or not math.isfinite(residual) or residual > tolerance:
        raise ValueError("Sample does not preserve lengths within the explicit roundoff budget")
    return SuffixPivotPose(end, (dx, dy, 0.0), ((pivot_index, angle), (pivot_index + 1, angle)), residual)
