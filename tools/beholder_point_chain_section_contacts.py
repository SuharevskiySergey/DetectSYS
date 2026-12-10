"""Manual, section-only contact collection for an isolated point-chain fixture."""

from dataclasses import dataclass
import math

from beholder_point_chain_contact_policy import ContactEvidence


@dataclass(frozen=True)
class SectionContactSource:
    path: str
    length_cm: float
    ready: bool  # Caller verified identity, geometry and the mode expected at this length.


@dataclass(frozen=True)
class SectionContactFrame:
    key: str  # Caller-produced snapshot of world, leg pose, and fixture configuration.
    sources: tuple[SectionContactSource, ...]  # In exact section index order.


@dataclass(frozen=True)
class SectionContactRow:
    index: int
    source_path: str
    skipped_zero: bool
    component_paths: tuple[str, ...] = ()


@dataclass(frozen=True)
class SectionContactReport:
    section_evidence: ContactEvidence
    rows: tuple[SectionContactRow, ...]
    reason: str = ""


def collect_section_contacts(*, point_count, read_frame, query, own_paths, external_paths):
    """Query each admitted nonzero source once, stopping on an incomplete result.

    The caller supplies the independently known point count, read-only callbacks
    and explicitly identified fixture component paths. `read_frame` must verify
    live provenance and expected sensor modes; `query` must use current geometry
    and return a decoded tuple, not treat unverified physics as an empty tuple.
    Frame comparison is a readback guard, not an atomic-world guarantee. `NONE`
    covers sections only; head evidence and motion policy are not evaluated here.
    """
    rows = []

    def unknown(reason):
        return SectionContactReport(ContactEvidence.UNKNOWN, tuple(rows), reason)

    def valid_path(path):
        return type(path) is str and bool(path) and path == path.strip()

    if (type(point_count) is not int or point_count < 2
            or not callable(read_frame) or not callable(query)
            or any(type(group) is not tuple or not all(map(valid_path, group))
                   for group in (own_paths, external_paths))):
        return unknown("Invalid point count, callback or fixture component paths")
    own, external = set(own_paths), set(external_paths)
    if len(own) != len(own_paths) or len(external) != len(external_paths) or own & external:
        return unknown("Duplicate or ambiguously classified fixture component")

    try:
        frame = read_frame()
        if (type(frame) is not SectionContactFrame or type(frame.key) is not str or not frame.key
                or type(frame.sources) is not tuple or len(frame.sources) != point_count - 1):
            return unknown("Incomplete or invalid section frame")
        seen = set()
        for index, source in enumerate(frame.sources):
            if (type(source) is not SectionContactSource or not valid_path(source.path)
                    or source.path in seen or source.path not in own or source.ready is not True
                    or type(source.length_cm) not in (int, float) or source.length_cm < 0
                    or not math.isfinite(source.length_cm)):
                return unknown(f"Section {index}: invalid or unconfirmed source")
            seen.add(source.path)

        hit_external = False
        for index, source in enumerate(frame.sources):
            if read_frame() != frame:
                return unknown(f"Section {index}: frame changed before observation")
            if source.length_cm == 0:
                rows.append(SectionContactRow(index, source.path, True))
                continue
            paths = query(source)
            if type(paths) is not tuple or not all(map(valid_path, paths)):
                return unknown(f"Section {index}: missing or malformed query result")
            rows.append(SectionContactRow(index, source.path, False, paths))
            if read_frame() != frame:
                return unknown(f"Section {index}: frame changed during query")
            if source.path in paths or any(path not in own and path not in external for path in paths):
                return unknown(f"Section {index}: unexpected overlap component")
            hit_external |= any(path in external for path in paths)
        if read_frame() != frame:
            return unknown("Frame changed before publication")
    except (AttributeError, OverflowError, RuntimeError, TypeError, ValueError) as error:
        return unknown(f"Observation failed: {error}")

    evidence = ContactEvidence.EXTERNAL_SECTION if hit_external else ContactEvidence.NONE
    return SectionContactReport(evidence, tuple(rows))
