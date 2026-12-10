"""Explicitly scoped static scalar preview. New sessions need permission."""

import importlib.util
import json
from pathlib import Path

import unreal

_owned = None
POSES = {"closed": 0.0, "half": 0.5, "open": 1.0}


def begin():
    global _owned
    if _owned is not None:
        raise RuntimeError("Preview already initialized; no retry")
    path = Path(unreal.Paths.project_dir()) / "tools/preview_lapa5_three_point_material.py"
    spec = importlib.util.spec_from_file_location("lapa5_circular_owned", str(path))
    _owned = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(_owned)
    # Reuse only ownership/camera/hash lifecycle; do NOT call three-anchor pose.
    _owned.MATERIAL = "/Game/BeholderPrototype/Materials/M_Lapa5_EyelidGeometry"
    _owned.begin()
    state = _owned._state
    state["data"]["preview_kind"] = "circular_scalar"
    state["actor"].set_actor_label("Lapa5CircularPreview_" + state["data"]["run"])
    _owned._record()


def pose(name):
    if _owned is None or _owned._state["actor"] is None:
        raise RuntimeError("No owned circular preview")
    state = _owned._state
    if state["editor"].get_game_world() is not None:
        raise RuntimeError("No preview during PIE")
    opening = POSES[name]
    state["mid"].set_scalar_parameter_value("Opening", opening)
    state["mid"].set_scalar_parameter_value("MaxApertureRadians", 1.0)
    state["data"]["poses"].append({"name": name, "opening": opening})
    _owned._record()
    print(json.dumps({"pose": name, "opening": opening}))


def cleanup():
    if _owned is None:
        raise RuntimeError("No owned preview; no actor search fallback")
    _owned.cleanup()
