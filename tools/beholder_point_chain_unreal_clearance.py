"""Editor-Python collision adapter candidate for one point-chain playback offer.

No queries on import, no pose application and no packaged-game dependency.
The caller owns the scene, collision filters and timing of query/application.
"""

from dataclasses import dataclass
import math
import struct

from beholder_point_chain_playback import CapsuleEnvelope


@dataclass(frozen=True)
class ClearanceResult:
    verdict: str  # clear, blocked, or unknown
    section_index: int | None  # None = eye; never a section-contact signal.
    component_paths: tuple[str, ...] = ()
    reason: str = ""


def _round_up_float32(value):
    # The Unreal shape size arguments are floats. Don't round them downward.
    if not 0.0 < value <= 3.4028234663852886e38:
        raise ValueError("Collision dimension outside positive float range")
    packed = struct.pack("<f", value)
    rounded = struct.unpack("<f", packed)[0]
    if rounded < value:
        bits = struct.unpack("<I", packed)[0]
        rounded = struct.unpack("<f", struct.pack("<I", bits + 1))[0]
    return rounded


def _xyz(vector):
    return vector.x, vector.y, vector.z


def _frame(actor):
    transform = actor.get_actor_transform()
    q = transform.rotation
    signature = (_xyz(transform.translation), (q.x, q.y, q.z, q.w), _xyz(transform.scale3d))
    if not all(math.isfinite(v) for group in signature for v in group):
        raise ValueError("Nonfinite leg transform")
    sx, sy, sz = signature[2]
    if not (sx == sy == sz and sx > 0.0):
        raise ValueError("Clearance requires positive uniform leg scale")
    return transform, signature, sx


class UnrealClearanceBatch:
    """Short-lived query context; create anew for each proposed playback step.

    Use a live leg actor as world context. Object types and exclusions are
    explicit. There is no automatic ignore of the body, other legs or ground.
    Configure own geometry and the socket separately; don't ignore a whole
    body as a workaround for intended eye seating.
    """

    def __init__(self, leg_actor, *, object_types, ignored_actors):
        import unreal

        if not isinstance(leg_actor, unreal.Actor):
            raise ValueError("Live leg actor required")
        self._world = leg_actor.get_world()
        if self._world is None:
            raise ValueError("Leg has no collision world")
        self._object_types = tuple(object_types)
        if not self._object_types or any(not isinstance(t, unreal.ObjectTypeQuery)
                                         for t in self._object_types):
            raise ValueError("Explicit Unreal collision object types required")
        self._ignored = tuple(ignored_actors)
        if any(not isinstance(actor, unreal.Actor) or actor.get_world() != self._world
               for actor in self._ignored):
            raise ValueError("Ignored actors must belong to the queried world")
        self._leg = leg_actor
        self._ue = unreal
        self._transform, self._signature, self._scale = _frame(leg_actor)
        self.last_result = None

    def _same_frame(self):
        return (self._leg.get_world() == self._world
                and _frame(self._leg)[1] == self._signature)

    def _query(self, envelope):
        u = self._ue
        if not self._same_frame():
            raise ValueError("Leg world or frame changed before overlap query")
        a, b = (self._transform.transform_location(u.Vector(*p))
                for p in (envelope.start, envelope.end))
        delta = tuple(y - x for x, y in zip(_xyz(a), _xyz(b)))
        distance = math.hypot(*delta)
        if not math.isfinite(distance) or (distance == 0 and envelope.start != envelope.end):
            raise ValueError("Invalid or collapsed world-space capsule axis")
        radius = _round_up_float32(envelope.radius_cm * self._scale)
        args = (list(self._object_types), u.PrimitiveComponent, list(self._ignored))
        if distance == 0:
            hits = u.SystemLibrary.sphere_overlap_components(self._leg, a, radius, *args)
        else:
            axis = u.Vector(*(d / distance for d in delta))
            center = u.Vector(*(x * 0.5 + y * 0.5 for x, y in zip(_xyz(a), _xyz(b))))
            rotation = u.MathLibrary.make_rot_from_z(axis)
            half_height = _round_up_float32(radius + distance * 0.5)
            if half_height <= radius:
                raise ValueError("Capsule spine below representable size")
            hits = u.SystemLibrary.capsule_overlap_components_with_orientation(
                self._leg, center, radius, half_height, rotation, *args,
            )
        if not self._same_frame():
            raise ValueError("Leg world or frame changed during overlap query")
        if hits is None:
            return ()  # Documented Python representation of no overlaps.
        components = tuple(hits)
        if any(not isinstance(c, u.PrimitiveComponent) for c in components):
            raise ValueError("Unexpected overlap result")
        return tuple(c.get_path_name() for c in components)

    def is_clear(self, envelope: CapsuleEnvelope) -> bool:
        return self.preflight_clearance(envelope) is True

    def preflight_clearance(self, envelope: CapsuleEnvelope) -> bool | None:
        """Preserve unknown for route selection; do not treat it as an obstacle."""
        if type(envelope) is not CapsuleEnvelope:
            raise ValueError("Playback capsule envelope required")
        try:
            paths = self._query(envelope)
            self.last_result = ClearanceResult(
                "blocked" if paths else "clear", envelope.section_index, paths,
            )
        except (AttributeError, TypeError, RuntimeError, ValueError, OverflowError) as error:
            self.last_result = ClearanceResult("unknown", envelope.section_index, reason=str(error))
            return None
        return self.last_result.verdict == "clear"
