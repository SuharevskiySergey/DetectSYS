"""Offline admission of repeated, evaluated head readbacks for a diagnostic sweep."""

from dataclasses import dataclass
import math

from beholder_point_chain import _number, _vector


@dataclass(frozen=True)
class HeadBoundsObservation:
    fixture_path: str
    game_time_s: float
    nail_angles_deg: tuple
    component_bounds: dict  # exact caller-admitted component path -> (minimum, maximum)
    evaluated_bones: dict  # bone name -> (world translation, quaternion xyzw, scale)


@dataclass(frozen=True)
class ObservedHeadEnvelope:
    minimum: tuple
    maximum: tuple
    observed_span_s: float


def admit_repeated_head_bounds(samples, *, fixture_path, component_paths, bone_names, min_span_s,
                               bounds_tolerance_cm, bone_position_tolerance_cm,
                               bone_rotation_tolerance_deg, bone_scale_tolerance):
    """Check bounded repeatability across caller-admitted readbacks, not future stability.

    The caller must authenticate the same stationary fixture and verify the
    reference frame during each capture. The output encloses observed AABBs
    only; it is not a mesh, collision or continuous-motion certificate.
    """
    if type(fixture_path) is not str or not fixture_path or type(samples) is not tuple or not 3 <= len(samples) <= 8:
        raise ValueError("Expected three to eight snapshots of one identified head fixture")

    def keys(values, label):
        if (type(values) is not tuple or not 1 <= len(values) <= 16
                or any(type(v) is not str or not v for v in values) or len(set(values)) != len(values)):
            raise ValueError(f"Expected unique explicit {label}")
        return set(values)

    components, bones = keys(component_paths, "component paths"), keys(bone_names, "bone names")
    span, bounds_eps, pos_eps, rot_eps, scale_eps = (
        _number(v, name) for v, name in (
            (min_span_s, "minimum game-time span"), (bounds_tolerance_cm, "bounds tolerance"),
            (bone_position_tolerance_cm, "bone position tolerance"),
            (bone_rotation_tolerance_deg, "bone rotation tolerance"),
            (bone_scale_tolerance, "bone scale tolerance")))
    if span <= 0 or min(bounds_eps, pos_eps, rot_eps, scale_eps) < 0 or rot_eps > 180:
        raise ValueError("Invalid repeatability tolerances or observation span")

    def quaternion(q):
        if not isinstance(q, (tuple, list)) or len(q) != 4:
            raise ValueError("Expected a bone quaternion")
        q = tuple(_number(v, "quaternion coordinate") for v in q)
        norm = math.hypot(*q)
        if abs(norm - 1) > 1e-6:
            raise ValueError("Unnormalized bone quaternion")
        return tuple(v / norm for v in q)

    parsed, previous_time = [], -1.0
    for sample in samples:
        if (type(sample) is not HeadBoundsObservation or sample.fixture_path != fixture_path
                or type(sample.component_bounds) is not dict or sample.component_bounds.keys() != components
                or type(sample.evaluated_bones) is not dict or sample.evaluated_bones.keys() != bones):
            raise ValueError("Fixture identity or readback inventory changed")
        time = _number(sample.game_time_s, "game time")
        if time < 0 or time <= previous_time:
            raise ValueError("Readbacks must have strictly increasing game time")
        previous_time = time
        angles = _vector(sample.nail_angles_deg, "claw command angles")
        if any(not 0 <= a <= 90 for a in angles):
            raise ValueError("Invalid claw command angles")
        bounds, transforms = {}, {}
        for name, value in sample.component_bounds.items():
            if not isinstance(value, (tuple, list)) or len(value) != 2:
                raise ValueError("Expected component minimum and maximum")
            lo, hi = (_vector(v, "component bound") for v in value)
            if any(a >= b for a, b in zip(lo, hi)):
                raise ValueError(f"Degenerate bounds: {name}")
            bounds[name] = lo, hi
        for name, value in sample.evaluated_bones.items():
            if not isinstance(value, (list, tuple)) or len(value) != 3:
                raise ValueError("Expected bone translation, rotation and scale")
            t, q, s = _vector(value[0], "bone translation"), quaternion(value[1]), _vector(value[2], "bone scale")
            if min(s) <= 0:
                raise ValueError(f"Invalid bone scale: {name}")
            transforms[name] = t, q, s
        for old_angles, old_bounds, old_transforms in parsed:
            if angles != old_angles:
                raise ValueError("Claw commands changed between samples")
            for name, (lo, hi) in bounds.items():
                a, b = old_bounds[name]
                if max(abs(x - y) for x, y in zip(lo + hi, a + b)) > bounds_eps:
                    raise ValueError(f"Component bounds changed: {name}")
            for name, (t, q, s) in transforms.items():
                a, b, c = old_transforms[name]
                chord = min(math.dist(q, b), math.dist(q, tuple(-v for v in b)))
                rotation_delta = math.degrees(4 * math.asin(min(1.0, chord * .5)))
                if (math.dist(t, a) > pos_eps or rotation_delta > rot_eps
                        or max(abs(x - y) for x, y in zip(s, c)) > scale_eps):
                    raise ValueError(f"Evaluated bone pose changed: {name}")
        parsed.append((angles, bounds, transforms))

    observed_span = previous_time - float(samples[0].game_time_s)
    if observed_span < span:
        raise ValueError("Insufficient game-time span for repeated observations")
    boxes = [box for _, bounds, _ in parsed for box in bounds.values()]
    return ObservedHeadEnvelope(tuple(min(lo[i] for lo, _ in boxes) for i in range(3)),
                                tuple(max(hi[i] for _, hi in boxes) for i in range(3)), observed_span)
