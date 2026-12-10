"""Offline reference for the exported, world-aligned isolated Chaos fixture."""

from dataclasses import dataclass
import math

from beholder_point_chain import _number, _vector
from beholder_point_chain_escape_source_face import SourceFaceHullReview, review_source_face_hull


@dataclass(frozen=True)
class FaceLiftBoundary:
    """Model equality boundary; a valid finish must exceed it, not use it."""

    lift_cm: float
    section_length_cm: float


@dataclass(frozen=True)
class FacePivotBoundary:
    """Equality at the model guard, not a permissible end pose."""

    angle_deg: float
    end_setback_cm: float
    end_rise_cm: float

    def fixed_collinear_neighbor_length_cm(self, *, initial_neighbor_length_cm):
        """Length at equality for an initially collinear, far-end-fixed neighbor."""
        length = _number(initial_neighbor_length_cm, "initial neighbor length")
        if length <= 0:
            raise ValueError("Expected positive initial neighbor length")
        required = math.hypot(length + self.end_setback_cm, self.end_rise_cm)
        if not math.isfinite(required) or required <= length:
            raise ValueError("Unrepresentable neighbor extension")
        return required


@dataclass(frozen=True)
class FacePivotReview:
    """Continuous one-face result for the ideal hull, not for the live chain."""

    final_gap_cm: float
    minimum_other_face_slack_cm: float


@dataclass(frozen=True)
class FixedNeighborPivotReview:
    peak_neighbor_length_cm: float
    peak_joint_bend_deg: float


def review_fixed_collinear_neighbor_pivot(*, section_length_cm, initial_neighbor_length_cm,
                                          angle_deg, max_neighbor_length_cm, max_joint_bend_deg):
    """Continuous kinematic limits for two ideal links with both outer ends fixed.

    The first link pivots at constant length; the initially collinear neighbor
    extends. This does not test either link's geometry, support, or clearance.
    """
    a = _number(section_length_cm, "section length")
    b = _number(initial_neighbor_length_cm, "initial neighbor length")
    angle = _number(angle_deg, "pivot angle")
    length_cap = _number(max_neighbor_length_cm, "neighbor length cap")
    bend_cap = _number(max_joint_bend_deg, "joint bend cap")
    if not (a > 0 and 0 < b <= length_cap and 0 < angle <= 90 and 0 <= bend_cap <= 180):
        raise ValueError("Invalid fixed-neighbor pivot dimensions or limits")

    theta = math.radians(angle)
    setback = a * (2 * math.sin(theta / 2)**2)
    rise = a * math.sin(theta)
    dx = b + setback
    peak_length = math.hypot(dx, rise)
    peak_bend = angle + math.degrees(math.atan2(rise, dx))
    if not math.isfinite(peak_length) or peak_length <= b or peak_bend <= angle:
        raise ValueError("Unrepresentable fixed-neighbor pivot geometry")
    # L² = b² + 2a(a+b)(1−cosθ) increases. The derivative of joint
    # bend in radians is (a+b)(a+b−a cosθ)/L², positive on this interval.
    if peak_length > length_cap:
        raise ValueError("Neighbor length cap exceeded during pivot")
    if peak_bend > bend_cap:
        raise ValueError("Joint bend cap exceeded during pivot")
    return FixedNeighborPivotReview(peak_length, peak_bend)


@dataclass(frozen=True)
class ChaosFaceModel:
    vertices: tuple
    fixed_end: tuple
    initial_length_cm: float
    box_min: tuple
    box_max: tuple

    def root_controlled_lift_boundary(self, *, model_guard_cm) -> FaceLiftBoundary:
        """Project the minimum final face gap for this ideal planar lift only.

        Requires a globally lowest radial vertex on the fixed end face. Does
        not check the face edges, length/bend limits or any live collision.
        """
        length = _number(self.initial_length_cm, "initial length")
        cosine = self._root_controlled_face_cosine(model_guard_cm, length)
        lift = length * (math.sqrt((1 - cosine) * (1 + cosine)) / cosine)
        final_length = length / cosine
        if not math.isfinite(lift) or not math.isfinite(final_length) or lift <= 0 or final_length <= length:
            raise ValueError("Unrepresentable model lift boundary")
        return FaceLiftBoundary(lift, final_length)

    def root_controlled_pivot_boundary(self, *, model_guard_cm) -> FacePivotBoundary:
        """One-face boundary for a rotation about the fixed end at constant length.

        The free end rises along +Y and retreats along X. No face-edge,
        whole-chain, bend, support or scene test is part of this calculation.
        """
        length = _number(self.initial_length_cm, "initial length")
        cosine = self._root_controlled_face_cosine(model_guard_cm, length)
        angle = math.degrees(math.acos(cosine))
        setback = length * (1 - cosine)
        rise = length * math.sqrt((1 - cosine) * (1 + cosine))
        if not 0 < angle < 90 or not 0 < setback < length or not 0 < rise < length:
            raise ValueError("Unrepresentable model pivot boundary")
        return FacePivotBoundary(angle, setback, rise)

    def _root_controlled_face_cosine(self, model_guard_cm, length):
        guard = _number(model_guard_cm, "model guard")
        distance = _number(self.fixed_end[1] - self.box_max[1], "face distance")
        if guard <= 0 or length <= 0 or distance <= guard:
            raise ValueError("Expected positive length and guard below the axis-to-face distance")
        hull = tuple(_vector(vertex, "model vertex") for vertex in self.vertices)
        if not 4 <= len(hull) <= 256 or any(not 0 <= u <= 1 for u, _, _ in hull):
            raise ValueError("Expected bounded model vertices within the axial span")
        lowest_y = min(y for _, y, _ in hull)
        if not any(u == 0 and y == lowest_y for u, y, _ in hull):
            raise ValueError("Lowest radial vertex is not on the fixed end face")
        if -lowest_y - distance <= guard:
            raise ValueError("Initial hull penetration does not exceed the model guard")

        # Every vertex has u >= 0 and y >= lowest_y. The witness at u=0
        # attains the minimum distance + lowest_y * cos(theta) in both models.
        cosine = (distance - guard) / -lowest_y
        if not 0 < cosine < 1:
            raise ValueError("Unrepresentable model boundary cosine")
        return cosine

    def review_constant_length_pivot(self, *, angle_deg, max_pivot_deg, model_guard_cm) -> FacePivotReview:
        """Check the entire ideal pivot against one box; no runtime clearance verdict.

        The caller's pivot cap is local to this model, not an adjacent-joint bend limit.
        """
        angle = _number(angle_deg, "pivot angle")
        cap = _number(max_pivot_deg, "pivot cap")
        guard = _number(model_guard_cm, "model guard")
        length = _number(self.initial_length_cm, "initial length")
        if not 0 < angle <= cap <= 90:
            raise ValueError("Expected a positive pivot within the explicit cap and 90 degrees")
        boundary = self.root_controlled_pivot_boundary(model_guard_cm=guard)
        if angle <= boundary.angle_deg:
            raise ValueError("Pivot does not strictly exceed the one-face threshold")
        root, lo, hi = (_vector(v, name) for v, name in (
            (self.fixed_end, "fixed end"), (self.box_min, "box min"), (self.box_max, "box max")))
        if any(a >= b for a, b in zip(lo, hi)):
            raise ValueError("Invalid box bounds")
        _, ys, zs = zip(*self.vertices)
        radial_y = max(abs(y) for y in ys)
        lowest_y = min(ys)
        # For the whole first quadrant, axial X lies in [0,a], transverse X
        # in [-radial_y,+radial_y], and Z stays fixed. Minimum Y is attained
        # at the root witness and is nondecreasing as the angle increases.
        slacks = (root[0] - radial_y - lo[0], hi[0] - root[0] - length - radial_y,
                  root[2] + min(zs) - lo[2], hi[2] - root[2] - max(zs),
                  root[1] + lowest_y - lo[1])
        if not all(math.isfinite(v) and v > guard for v in slacks):
            raise ValueError("Box edge or opposite-face slack not established for the full pivot")
        final_gap = root[1] - hi[1] + lowest_y * math.cos(math.radians(angle))
        if not math.isfinite(final_gap) or final_gap <= guard:
            raise ValueError("Final model separation does not strictly exceed the guard")
        return FacePivotReview(final_gap, min(slacks))

    def review(self, *, lift_cm, model_guard_cm) -> SourceFaceHullReview:
        """Conditional geometry only; model_guard_cm is not a Chaos margin."""
        return review_source_face_hull(
            vertices=self.vertices, fixed_end=self.fixed_end,
            initial_length_cm=self.initial_length_cm, lift_cm=lift_cm,
            box_min=self.box_min, box_max=self.box_max, margin_cm=model_guard_cm,
        )


def _record(value, name):
    if not isinstance(value, dict):
        raise ValueError(f"Missing {name} record")
    return value


def _axis_frame(row, *, section):
    frame = _record(row.get("body_world"), "body frame")
    if _vector(frame.get("scale_xyz"), "body scale") != (1, 1, 1):
        raise ValueError("Expected a rigid body frame")
    rotation = frame.get("rotation_xyzw")
    if not isinstance(rotation, (list, tuple)) or len(rotation) != 4:
        raise ValueError("Expected a body quaternion")
    x, y, z, w = (_number(v, "body quaternion") for v in rotation)
    if abs(math.hypot(x, y, z, w) - 1) > 1e-6:
        raise ValueError("Body quaternion is not near unit length")
    # Exact direction tests, invariant under the quaternion's common factor/sign.
    # The norm check above only admits the serialized near-unit representation.
    if x != 0 or z != 0 or (y != w if section else y != 0):
        raise ValueError("Unexpected body axis or roll for the isolated fixture")
    return _vector(frame.get("translation_cm"), "body center")


def prepare_chaos_face_model(snapshot):
    """Map schema v1 to ideal +X/+Y geometry; do not authenticate a live pair.

    Uses registered wrapper scale once, not component scale. The model fixed
    end is the physical hull's negative axial plane, not a measured leg joint.
    Runtime scale evolution, roll and query margins are outside this mapping.
    """
    snapshot = _record(snapshot, "snapshot")
    if (type(snapshot.get("schema_version")) is not int or snapshot["schema_version"] != 1
            or snapshot.get("motion_authorized") is not False
            or snapshot.get("atomic_pair_read") is not False):
        raise ValueError("Expected a raw isolated snapshot, schema v1")
    world = snapshot.get("world_path")
    section, block = (_record(snapshot.get(role), role) for role in ("section", "block"))
    paths = section.get("component_path"), block.get("component_path")
    if (not isinstance(world, str) or not world.startswith("/Temp/UEDPIE_0_")
            or any(not isinstance(path, str) or not path.startswith(world + ":PersistentLevel.") for path in paths)
            or paths[0] == paths[1]):
        raise ValueError("Expected two distinct components in the isolated PIE fixture")
    if (section.get("wrapper_kind") != "ScaledConvex" or block.get("wrapper_kind") != "None"
            or any(row.get("has_outer_transform") is not False for row in (section, block))):
        raise ValueError("Unsupported live shape wrapper layout")
    center = _axis_frame(section, section=True)
    box_center = _axis_frame(block, section=False)
    sx, sy, sz = _vector(section.get("wrapper_scale_xyz"), "convex wrapper scale")
    if min(sx, sy, sz) <= 0 or _vector(block.get("wrapper_scale_xyz"), "box scale") != (1, 1, 1):
        raise ValueError("Invalid registered wrapper scale")
    raw = section.get("inner_convex_vertices_cm")
    if not isinstance(raw, (list, tuple)) or not 4 <= len(raw) <= 256:
        raise ValueError("Expected a bounded vertex list")
    # +Z -> +X, +Y -> +Y, +X -> -Z, preserving the recorded radial phase.
    scaled = tuple(_vector((z * sz, y * sy, -x * sx), "scaled vertex")
                   for x, y, z in (_vector(v, "inner vertex") for v in raw))
    lo, hi = min(v[0] for v in scaled), max(v[0] for v in scaled)
    length = _number(hi - lo, "axial length")
    if lo != -hi or length <= 0:
        raise ValueError("Expected a positive hull centered between its axial ends")
    vertices = tuple(((x - lo) / length, y, z) for x, y, z in scaled)
    box_min, box_max = (
        _vector(tuple(c + v for c, v in zip(box_center, _vector(block.get(key), key))), key)
        for key in ("inner_box_min_cm", "inner_box_max_cm")
    )
    if any(a >= b for a, b in zip(box_min, box_max)):
        raise ValueError("Invalid world box bounds")
    root = _vector((center[0] + lo, center[1], center[2]), "model fixed end")
    return ChaosFaceModel(vertices, root, length, box_min, box_max)
