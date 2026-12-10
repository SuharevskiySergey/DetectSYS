"""Unexecuted read-only handle helpers for a future authorized preview session.

No actor/component creation, reconstruction, registration, rig or asset I/O.
Python bindings below still require separately authorized editor preflight.
"""

import unreal


def associated_object(handle):
    library = unreal.SubobjectDataBlueprintFunctionLibrary
    if not library.is_handle_valid(handle):
        raise RuntimeError("Invalid subobject handle")
    data = library.get_data(handle)
    obj = library.get_associated_object(data)
    if obj is None:
        raise RuntimeError("Handle has no associated object")
    return obj


def exact_actor_handle(handles, actor):
    """Select by identity, never array index/name/fuzzy or Blueprint fallback."""
    library = unreal.SubobjectDataBlueprintFunctionLibrary
    matches = []
    for handle in handles:
        if not library.is_handle_valid(handle):
            continue
        data = library.get_data(handle)
        if library.is_actor(data) and library.get_associated_object(data) == actor:
            matches.append(handle)
    if len(matches) != 1:
        raise RuntimeError("Exactly one handle for the owned actor required")
    return matches[0]


def exact_component(handle, actor, expected_class):
    """GetAssociatedObject has fallback branches: prove ownership independently."""
    obj = associated_object(handle)
    if not isinstance(obj, expected_class) or not isinstance(obj, unreal.ActorComponent):
        raise RuntimeError("Unexpected component class")
    if obj.get_owner() != actor or obj.get_outer() != actor:
        raise RuntimeError("Foreign or template component refused")
    owned = actor.get_components_by_class(unreal.ActorComponent)
    if obj not in owned:
        raise RuntimeError("Component absent from owned actor component list")
    return obj
