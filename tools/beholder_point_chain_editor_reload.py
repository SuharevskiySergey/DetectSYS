"""Explicit editor-only preparation for the manual point-chain check."""

import importlib
import importlib.util
from pathlib import Path
import sys


_MODULES = ("beholder_point_chain_unreal_track", "beholder_point_chain_unreal_retraction")
_ESCAPE_MODULES = (
    "beholder_point_chain_face_separation",
    "beholder_point_chain_escape_candidate",
    "beholder_point_chain_escape_fixture",
    "beholder_point_chain_escape_fixture_probe",
)
_SESSION_BINDINGS = (
    "select_unreal_retraction_candidate",
    "preflight_unreal_blueprint_retraction_track",
    "step_unreal_blueprint_retraction_track",
)


def refresh_manual_check_adapters():
    """Return (track_api, session_api) before PIE, with no active point-chain runs.

    The caller must not reuse previously imported functions or existing runs.
    This changes the editor's Python module state, not the scene; it does not
    start PIE or attempt a diagnostic. An exception means do not start PIE.
    """
    track_api, session_api = _refresh_project_tools(_MODULES)
    if "_section_frame_from_readback" not in track_api._capture_retraction_start.__code__.co_names:
        raise RuntimeError("Loaded adapter does not use the frame correction; do not start PIE")
    if "_selector_output_values" not in track_api.select_unreal_retraction_candidate.__code__.co_names:
        raise RuntimeError("Loaded adapter does not decode selector array echoes; do not start PIE")
    if "_step_output_values" not in track_api.step_unreal_blueprint_retraction_track.__code__.co_names:
        raise RuntimeError("Loaded adapter does not decode step array echoes; do not start PIE")
    if "_directed_preflight_output_values" not in track_api.preflight_unreal_blueprint_retraction_track.__code__.co_names:
        raise RuntimeError("Loaded adapter does not decode directed preflight array echoes; do not start PIE")
    for name in _SESSION_BINDINGS:
        if getattr(session_api, name) is not getattr(track_api, name):
            raise RuntimeError(f"Session refers to a stale adapter function: {name}")
    return track_api, session_api


def refresh_escape_fixture_adapter():
    """Refresh escape dependencies before importing the fixture in edit mode.

    Do not reuse earlier fixture objects. Does not start PIE or build the layout.
    """
    face, candidate, fixture, probe = _refresh_project_tools(_ESCAPE_MODULES)
    if (candidate.ChainPlaneEyeReference is not face.ChainPlaneEyeReference
            or candidate.review_chain_plane_escape_with_tip_eye is not face.review_chain_plane_escape_with_tip_eye
            or fixture.EscapeBox is not candidate.EscapeBox
            or fixture.review_two_section_escape is not candidate.review_two_section_escape
            or probe.build_escape_fixture_placements is not fixture.build_escape_fixture_placements
            or not callable(fixture.build_escape_fixture_placements)):
        raise RuntimeError("Escape fixture refers to stale bindings; do not start PIE")
    return fixture


def _refresh_project_tools(names):
    import unreal

    editor = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)
    if editor.get_game_world() is not None:
        raise RuntimeError("Do not refresh point-chain adapters while PIE is active")

    project_tools = (Path(unreal.Paths.project_dir()).resolve() / "tools").resolve()
    if Path(__file__).resolve().parent != project_tools:
        raise RuntimeError("Point-chain reload helper is not from this project's tools directory")

    search_root = str(project_tools)
    sys.path.insert(0, search_root)
    try:
        importlib.invalidate_caches()
        expected = {name: (project_tools / (name + ".py")).resolve(strict=True) for name in names}
        for name in names:
            spec = importlib.util.find_spec(name)
            if spec is None or spec.origin is None or Path(spec.origin).resolve() != expected[name]:
                raise RuntimeError(f"Unexpected module origin: {name}")

        loaded = []
        for name in names:
            cached = sys.modules.get(name)
            module = importlib.reload(cached) if cached is not None else importlib.import_module(name)
            if Path(module.__file__).resolve() != expected[name]:
                raise RuntimeError(f"Loaded the wrong project module: {name}")
            loaded.append(module)
    finally:
        sys.path.remove(search_root)

    return tuple(loaded)
