"""One native-to-Python handoff while the temporary PIE fixture is alive."""

from dataclasses import asdict
import json
from pathlib import Path

import unreal

from beholder_point_chain_unreal_eye_sweep import probe_stock_eye_sweep


ROOT = Path(__file__).resolve().parent
REPORT = ROOT / 'EyeSweepReport.json'
CLEAR_REPORT = ROOT / 'ClearSweepReport.json'
PIE_MAP = '/Game/ThirdPerson/UEDPIE_0_Lvl_ThirdPerson.Lvl_ThirdPerson'
_armed = False
_consumed = False
_clear = False
_preflight_track = False
_manual = False
_reverse = False
_seating = False
_seat_once = False
_extend_once = False


def arm():
    global _armed, _clear, _preflight_track, _manual, _reverse, _seating, _seat_once, _extend_once
    project = Path(unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_dir())).resolve()
    command_line = unreal.SystemLibrary.get_command_line()
    eye = unreal.SystemLibrary.parse_param(command_line, 'BeholderChaosReadbackStockEyeSweep')
    clear = unreal.SystemLibrary.parse_param(command_line, 'BeholderChaosReadbackStockClearSweep')
    preflight_track = unreal.SystemLibrary.parse_param(command_line, 'BeholderClearTrackPreflight')
    manual = unreal.SystemLibrary.parse_param(command_line, 'BeholderClearManualPass')
    reverse = unreal.SystemLibrary.parse_param(command_line, 'BeholderClearReversePass')
    seating = unreal.SystemLibrary.parse_param(command_line, 'BeholderClearSeatingPreflight')
    seat_once = unreal.SystemLibrary.parse_param(command_line, 'BeholderClearSeatOnce')
    extend_once = unreal.SystemLibrary.parse_param(command_line, 'BeholderClearExtendOnce')
    if (_armed or _consumed or REPORT.exists() or CLEAR_REPORT.exists() or project != ROOT
            or not (ROOT / 'BeholderChaosStockHost.uproject').is_file()
            or not (ROOT / 'CopyReceipt.json').is_file()
            or not unreal.SystemLibrary.parse_param(command_line, 'BeholderChaosReadbackStock')
            or eye == clear or (preflight_track and not clear)
            or (manual and not (clear and preflight_track))
            or (reverse and not manual)
            or (seating and (not clear or preflight_track or manual or reverse)) or (seat_once and not seating)
            or (extend_once and not seat_once)
            or unreal.SystemLibrary.parse_param(command_line, 'BeholderChaosReadbackStockMtd')):
        raise RuntimeError('Eye sweep handoff requires a fresh opted-in copied host')
    _clear = clear
    _preflight_track = preflight_track
    _manual = manual
    _reverse = reverse
    _seating = seating
    _seat_once = seat_once
    _extend_once = extend_once
    _armed = True


def run(leg_path, leg_tag, block_path, block_tag):
    global _armed, _consumed
    if not _armed or _consumed or REPORT.exists() or CLEAR_REPORT.exists():
        raise RuntimeError('Eye sweep handoff is not available')
    _armed = False
    _consumed = True
    world = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world()
    if world is None or world.get_path_name() != PIE_MAP:
        raise RuntimeError('Wrong PIE world for native eye sweep handoff')
    result, eye = probe_stock_eye_sweep(world, leg_path=leg_path, leg_tag=leg_tag,
                                       block_path=block_path, block_tag=block_tag, clear_control=_clear,
                                        preflight_track=_preflight_track, manual_pass=_manual, reverse_pass=_reverse,
                                         seating_preflight=_seating, execute_seating=_seat_once,
                                         execute_extension=_extend_once)
    report = CLEAR_REPORT if _clear else REPORT
    with report.open('x', encoding='utf-8') as stream:
        json.dump({'result': asdict(result), 'eye': eye, 'clear_control': _clear, 'motion_authorized': _manual or _seat_once}, stream,
                  indent=2, allow_nan=False)
    if result.status not in ('PREDICTED_BLOCK', 'CLEAR_CONTROL_MATCHED' if _clear else 'SOURCE_PAIR_UNRESOLVED'):
        raise RuntimeError(f'Eye sweep stopped: {result.status}: {result.reason}')
    if _preflight_track:
        preflight = eye.get('track_preflight', {}).get('blueprint')
        if preflight != {'status': 'passed', 'failure_stage': 0, 'unconfirmed_from_index': -1}:
            raise RuntimeError(f'Clear fixture track not admitted: {result.status}; {preflight}')
    if _manual and eye.get('manual_pass', {}).get('status') != 'completed':
        raise RuntimeError(f'Manual pass stopped: {eye.get("manual_pass")}')
    if _reverse and eye.get('reverse_pass', {}).get('status') != 'completed':
        raise RuntimeError(f'Reverse pass stopped: {eye.get("reverse_pass")}')
    if _seating and eye.get('seating_preflight', {}).get('status') != 'passed':
        seating = eye.get('seating_preflight', {})
        raise RuntimeError(f'Seating/extension stopped: {seating.get("reason", result.status)}; '
                           f'{seating.get("extension", seating.get("blueprint"))}')
    if _extend_once and eye['seating_preflight'].get('extension', {}).get('status') != 'completed':
        raise RuntimeError('Expected one completed guarded extension')
