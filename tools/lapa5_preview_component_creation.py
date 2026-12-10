"""UNEXECUTED draft: native transient actor components via editor subsystem.

Requires explicit creation/reconstruction/editor-broadcast permission. No calls
at import time. Not integrated into the existing preview session entrypoints.
"""

import unreal

from lapa5_preview_component_handles import exact_actor_handle, exact_component


class OwnedPreviewComponentBuilder:
    """Single-attempt builder; failure may leave a component on the owned actor.

    Caller must destroy ONLY its exact owned preview actor on failure. Never
    retry add automatically: a failed return can follow successful mutation.
    """

    def __init__(self, actor, expected_path):
        self.actor = actor
        self.expected_path = expected_path
        self.started = False

    def _check_actor(self):
        if self.actor.get_path_name() != self.expected_path:
            raise RuntimeError("Owned actor identity drift")
        if self.actor.get_class() != unreal.StaticMeshActor.static_class():
            raise RuntimeError("Only native StaticMeshActor preview supported")
        editor = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)
        if editor.get_game_world() is not None:
            raise RuntimeError("No creation during PIE")
        if self.actor.get_world() != editor.get_editor_world():
            raise RuntimeError("Preview must belong to current editor world")

    def create(self):
        if self.started:
            raise RuntimeError("Single attempt only; cleanup instead of retry")
        self.started = True
        self._check_actor()
        subsystem = unreal.get_engine_subsystem(unreal.SubobjectDataSubsystem)
        if subsystem is None:
            raise RuntimeError("Subobject subsystem unavailable")
        classes = (unreal.StaticMeshComponent, unreal.StaticMeshComponent,
                   unreal.SkeletalMeshComponent, unreal.ControlRigComponent)
        result = {}
        for role, cls in zip(("iris", "pupil", "mesh", "rig"), classes):
            self._check_actor()
            # Reconstruction can invalidate earlier handles: gather again.
            handles = subsystem.k2_gather_subobject_data_for_instance(self.actor)
            parent = exact_actor_handle(handles, self.actor)
            before = tuple(self.actor.get_components_by_class(unreal.ActorComponent))
            params = unreal.AddNewSubobjectParams()
            params.set_editor_property("parent_handle", parent)
            params.set_editor_property("new_class", cls)
            params.set_editor_property("blueprint_context", None)
            params.set_editor_property("conform_transform_to_parent", False)
            # Do not use skip_mark_blueprint_modified to conceal wrong context.
            handle, reason = subsystem.add_new_subobject(params)
            self._check_actor()
            component = exact_component(handle, self.actor, cls)
            if component in before or component in result.values():
                raise RuntimeError("New component identity not unique: " + str(reason))
            component.set_component_tick_enabled(False)
            result[role] = component
            # Reconstruction must not silently replace previously returned parts.
            current = self.actor.get_components_by_class(unreal.ActorComponent)
            if any(part not in current or part.get_owner() != self.actor
                   for part in result.values()):
                raise RuntimeError("Reconstruction replaced owned preview component")
        return result
