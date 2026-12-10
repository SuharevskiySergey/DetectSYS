"""Draft admission for section-sensor filters; no Unreal imports or writes."""

from dataclasses import dataclass


@dataclass(frozen=True)
class SectionContactFilters:
    sensor_type: str
    movement_types: tuple[str, ...]
    contact_target_types: tuple[str, ...]


def admit_section_contact_filters(*, sensor_type, movement_types, contact_target_types):
    """Check already resolved object-type names, not trace responses or enum slots.

    Callers must resolve names through the effective engine configuration and
    provide the complete movement filter for the operation, including extras.
    This does not prove target channels cover all geometry in a level.
    """
    def check_name(name):
        if type(name) is not str or not name or name != name.strip():
            raise ValueError("Expected a nonempty resolved object-type name")
        return name.casefold()

    def check_filter(values):
        if not isinstance(values, (list, tuple)) or not values:
            raise ValueError("Expected an explicit nonempty object-type filter")
        keys = {check_name(value) for value in values}
        if len(keys) != len(values):
            raise ValueError("Duplicate object type in filter")
        return keys

    sensor = check_name(sensor_type)
    if sensor in {
        "worldstatic", "worlddynamic", "pawn", "physicsbody", "vehicle", "destructible",
    }:
        raise ValueError("Use a dedicated sensor object type, not a stock obstacle type")
    movement = check_filter(movement_types)
    targets = check_filter(contact_target_types)
    if not {"worldstatic", "worlddynamic"} <= movement:
        raise ValueError("Movement filter must retain WorldStatic and WorldDynamic")
    if sensor in movement or sensor in targets:
        raise ValueError("The dedicated sensor object type cannot be a movement or contact target")
    if not movement <= targets:
        raise ValueError("Contact filter must retain each configured movement obstacle type")
    return SectionContactFilters(sensor_type, tuple(movement_types), tuple(contact_target_types))
