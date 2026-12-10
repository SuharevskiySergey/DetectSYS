"""Static samples for a future scoped Chaos diagnostic; no Unreal calls."""

from dataclasses import dataclass
import math

from beholder_point_chain_escape_candidate import EscapeBox, review_two_section_escape


@dataclass(frozen=True)
class EscapeFixtureSample:
    fraction: float
    points: tuple[tuple[float, float, float], ...]
    # Ordered as section 0, section 1, eye. IDs designate exact components, not owners.
    primary_only: tuple[tuple[str, ...], ...]
    with_sibling: tuple[tuple[str, ...], ...]


@dataclass(frozen=True)
class EscapeFixtureShape:
    role: str
    mesh: str
    center_cm: tuple[float, float, float]
    scale: tuple[float, float, float]
    # Cylinder local +Z must aim in this direction; sphere and box use identity.
    axial_direction: tuple[float, float, float] | None = None


@dataclass(frozen=True)
class EscapeFixturePlacement:
    sample: EscapeFixtureSample
    sources: tuple[EscapeFixtureShape, ...]
    primary: EscapeFixtureShape
    sibling: EscapeFixtureShape


POINTS = ((0, 4, 0), (30, 4, 0), (60, 4, 0))
LIFT_CM = 25
DIAMETERS_CM = (10, 4)
EYE_RADIUS_CM = 3
PRIMARY = EscapeBox("primary", (-10, -20, -10), (40, 0, 10))
SIBLING = EscapeBox("sibling", (29.5, 16, -.5), (30.5, 17, .5))


def build_escape_fixture():
    """Return fixed endpoints and exact raw hit expectations for three poses.

    Both obstacle components must have the same owner in the live control.
    The sibling is disabled in the first pass, enabled in the second. These
    are discrete expectations, not a live body check or trajectory clearance.
    """
    model = dict(points=POINTS, lift_cm=LIFT_CM, diameters_cm=DIAMETERS_CM,
                 eye_radius_cm=EYE_RADIUS_CM, max_length_cm=40, max_bend_degrees=90,
                 margin_cm=.01, contact_box=PRIMARY)
    base = review_two_section_escape(**model, other_boxes=())
    blocked = review_two_section_escape(**model, other_boxes=(SIBLING,))
    if base.verdict != "MODEL_ONLY" or blocked.blocked_by != SIBLING.component_id:
        raise ValueError("Control geometry no longer matches the review")
    samples = []
    for t in (0.0, .5, 1.0):
        points = (POINTS[0], (30, 4 + LIFT_CM * t, 0), POINTS[2])
        primary = ((PRIMARY.component_id,), (), ()) if t < base.contact.exit_fraction else ((), (), ())
        both = ((PRIMARY.component_id, SIBLING.component_id), (SIBLING.component_id,), ()) if t == .5 else primary
        samples.append(EscapeFixtureSample(t, points, primary, both))
    return tuple(samples)


def build_escape_fixture_placements():
    """Return three separated layouts for the stock 100 cm basic shapes.

    Scale is for registered components, not for a hypothetical query transform.
    Both box placements in each sample belong to a single obstacle actor.
    This recipe does not spawn actors, configure physics, or run any queries.
    """
    placements = []
    for index, sample in enumerate(build_escape_fixture()):
        origin = (8000 + 300 * index, 8000, 8000)

        def world(point):
            return tuple(a + b for a, b in zip(origin, point))

        def box_shape(box):
            center = tuple((a + b) * .5 for a, b in zip(box.minimum, box.maximum))
            scale = tuple((b - a) / 100 for a, b in zip(box.minimum, box.maximum))
            return EscapeFixtureShape(box.component_id, "Cube", world(center), scale)

        sources = []
        for k, (a, b, diameter) in enumerate(zip(sample.points, sample.points[1:], DIAMETERS_CM)):
            delta = tuple(y - x for x, y in zip(a, b))
            length = math.hypot(*delta)
            center = world(tuple((x + y) * .5 for x, y in zip(a, b)))
            sources.append(EscapeFixtureShape(
                f"section_{k}", "Cylinder", center,
                (diameter / 100, diameter / 100, length / 100), tuple(x / length for x in delta),
            ))
        sources.append(EscapeFixtureShape("eye", "Sphere", world(sample.points[-1]), (EYE_RADIUS_CM / 50,) * 3))
        placements.append(EscapeFixturePlacement(sample, tuple(sources), box_shape(PRIMARY), box_shape(SIBLING)))
    return tuple(placements)
