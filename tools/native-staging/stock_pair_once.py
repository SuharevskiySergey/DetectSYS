"""One-shot editor driver for the opted-in temporary stock-pair host."""

import json
from pathlib import Path
import sys
import time

import unreal


ROOT = Path(__file__).resolve().parent
MAP = '/Game/ThirdPerson/Lvl_ThirdPerson.Lvl_ThirdPerson'
PIE_MAP = '/Game/ThirdPerson/UEDPIE_0_Lvl_ThirdPerson.Lvl_ThirdPerson'
REPORT = ROOT / 'Report' / 'index.json'
TRACE = ROOT / 'Driver.txt'
SNAPSHOT = ROOT / 'Saved' / 'BeholderChaosStockPairSnapshot.json'
MTD_SNAPSHOT = ROOT / 'Saved' / 'BeholderChaosStockPairMtdSnapshot.json'
EYE_REPORT = ROOT / 'EyeSweepReport.json'
CLEAR_REPORT = ROOT / 'ClearSweepReport.json'
RIM_REPORT = ROOT / 'StockRimReadback.txt'
ARTIFACTS = (SNAPSHOT, MTD_SNAPSHOT, EYE_REPORT, CLEAR_REPORT, RIM_REPORT)


def record(message):
    with TRACE.open('a', encoding='utf-8') as stream:
        stream.write(message + '\n')


def main():
    project_dir = Path(unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_dir())).resolve()
    command_line = unreal.SystemLibrary.get_command_line()
    if (project_dir != ROOT or not (ROOT / 'BeholderChaosStockHost.uproject').is_file()
            or not (ROOT / 'CopyReceipt.json').is_file()
            or not unreal.SystemLibrary.parse_param(command_line, 'BeholderChaosReadbackStock')
            or any(p.exists() for p in (TRACE, REPORT, *ARTIFACTS))):
        raise RuntimeError('Stock driver requires the fresh, opted-in copied project')
    probe_mtd = unreal.SystemLibrary.parse_param(command_line, 'BeholderChaosReadbackStockMtd')
    probe_eye = unreal.SystemLibrary.parse_param(command_line, 'BeholderChaosReadbackStockEyeSweep')
    probe_clear = unreal.SystemLibrary.parse_param(command_line, 'BeholderChaosReadbackStockClearSweep')
    check_track = unreal.SystemLibrary.parse_param(command_line, 'BeholderClearTrackPreflight')
    manual = unreal.SystemLibrary.parse_param(command_line, 'BeholderClearManualPass')
    reverse = unreal.SystemLibrary.parse_param(command_line, 'BeholderClearReversePass')
    seating = unreal.SystemLibrary.parse_param(command_line, 'BeholderClearSeatingPreflight')
    seat_once = unreal.SystemLibrary.parse_param(command_line, 'BeholderClearSeatOnce')
    extend_once = unreal.SystemLibrary.parse_param(command_line, 'BeholderClearExtendOnce')
    rim = unreal.SystemLibrary.parse_param(command_line, 'BeholderChaosReadbackStockRim')
    if (sum((probe_mtd, probe_eye, probe_clear)) > 1 or (check_track and not probe_clear)
            or (manual and not (probe_clear and check_track)) or (reverse and not manual)
            or (seating and (not probe_clear or check_track or manual or reverse)) or (seat_once and not seating)
            or (extend_once and not seat_once)
            or (rim and (not probe_clear or check_track or manual or reverse or seating))):
        raise RuntimeError('Choose exactly one stock diagnostic')
    test = ('Beholder.ChaosReadback.StockClearSweep' if probe_clear else
            'Beholder.ChaosReadback.StockEyeSweep' if probe_eye else
            'Beholder.ChaosReadback.StockMtd' if probe_mtd else 'Beholder.ChaosReadback.StockPair')
    artifact = RIM_REPORT if rim else CLEAR_REPORT if probe_clear else EYE_REPORT if probe_eye else MTD_SNAPSHOT if probe_mtd else SNAPSHOT
    level = unreal.get_editor_subsystem(unreal.LevelEditorSubsystem)
    editor = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)
    world = editor.get_editor_world()
    if level.is_in_play_in_editor() or editor.get_game_world() is not None or not world or world.get_path_name() != MAP:
        raise RuntimeError('Expected the copied stock map already open with no PIE session')
    if (probe_eye or probe_clear) and not rim:
        sys.path[0:0] = [str(ROOT), str(ROOT / 'tools')]
        import stock_eye_sweep_handoff
        if Path(stock_eye_sweep_handoff.__file__).resolve() != ROOT / 'stock_eye_sweep_handoff.py':
            raise RuntimeError('Unexpected eye sweep handoff module')
        stock_eye_sweep_handoff.arm()

    phase, deadline = 'start', time.monotonic() + 25
    handle = None
    owned = False

    def shutdown():
        unreal.unregister_slate_post_tick_callback(handle)
        unreal.EditorPythonScripting.set_keep_python_script_alive(False)

    def finish():
        nonlocal phase, deadline
        if owned and level.is_in_play_in_editor():
            phase, deadline = 'ending', time.monotonic() + 15
            level.editor_request_end_play()
            record('PIE_END_REQUESTED')
        else:
            shutdown()

    def advance(_delta):
        nonlocal phase, deadline, owned
        try:
            if time.monotonic() > deadline:
                raise RuntimeError('Deadline exceeded: ' + phase)
            if phase == 'start':
                if level.is_in_play_in_editor() or editor.get_game_world() is not None:
                    raise RuntimeError('Unexpected PIE before start')
                phase, deadline = 'beginning', time.monotonic() + 90
                level.editor_request_begin_play()
                owned = True
                record('PIE_BEGIN_REQUESTED')
            elif phase == 'beginning':
                pie = editor.get_game_world()
                if pie and pie.get_path_name() != PIE_MAP:
                    raise RuntimeError('Unexpected PIE map: ' + pie.get_path_name())
                game_state = unreal.GameplayStatics.get_game_state(pie) if pie else None
                if level.is_in_play_in_editor() and game_state and game_state.has_begun_play():
                    record('PIE_BEGUN ' + pie.get_path_name())
                    phase, deadline = 'test', time.monotonic() + 90
                    unreal.SystemLibrary.execute_console_command(editor.get_editor_world(), 'Automation RunTests ' + test)
                    record('TEST_DISPATCHED ' + test)
            elif phase == 'test':
                pie = editor.get_game_world()
                if not level.is_in_play_in_editor() or not pie or pie.get_path_name() != PIE_MAP:
                    raise RuntimeError('Stock PIE ended or changed before report')
                if REPORT.is_file():
                    rows = json.loads(REPORT.read_text(encoding='utf-8-sig'))['tests']
                    if len(rows) != 1 or rows[0]['fullTestPath'] != test:
                        raise RuntimeError('Unexpected Automation test selection')
                    row = rows[0]
                    record('TEST_STATE ' + str(row['state']))
                    if row['state'] != 'Success' or row['errors'] != 0 or row['warnings'] != 0:
                        raise RuntimeError('Automation did not complete cleanly; see report')
                    if not artifact.is_file() or any(p.exists() for p in ARTIFACTS if p != artifact):
                        raise RuntimeError('Unexpected stock diagnostic output')
                    if rim:
                        header = artifact.read_text(encoding='utf-8').splitlines()
                        if len(header) < 2 or header[0] != 'STOCK_RIM_READBACK motion_authorized=false':
                            raise RuntimeError('Invalid stock rim readback artifact')
                        record('STOCK_RIM_READBACK captured')
                    elif probe_eye or probe_clear:
                        eye_report = json.loads(artifact.read_text(encoding='utf-8'))
                        result = eye_report['result']
                        status, calls = result['status'], result['calls']
                        completed = 'CLEAR_CONTROL_MATCHED' if probe_clear else 'SOURCE_PAIR_UNRESOLVED'
                        if (eye_report['motion_authorized'] is not (manual or seat_once) or eye_report['eye']['eye_query_proxy_only'] is not True
                                or eye_report['clear_control'] is not probe_clear
                                or type(calls) is not int or not 1 <= calls <= 44
                                or status not in ('PREDICTED_BLOCK', completed)
                                or (status == completed and calls != 44)
                                or (status == 'CLEAR_CONTROL_MATCHED' and result['hits'])):
                            raise RuntimeError('Unadmitted eye sweep report')
                        record(f'EYE_SWEEP {status} calls={calls}')
                        seat = eye_report['eye'].get('seating_preflight')
                        if seating:
                            if (not isinstance(seat, dict) or seat.get('status') != 'passed'
                                    or seat.get('motion_authorized') is not False
                                    or seat.get('blueprint') != {'status': 'passed', 'failure_stage': 0,
                                                                 'unconfirmed_from_index': -1}
                                    or [(c['case'], c['matched']) for c in seat['controls']] != [
                                        ('axial_approach', True), ('socket_center', True), ('rim_positive_control', True)]
                                    or seat['track']['point_count'] != 11 or seat['track']['pose_count'] != 41):
                                raise RuntimeError('Seating preflight not fully verified')
                            record('CLEAR_SEATING_PREFLIGHT passed poses=41')
                            if seat_once:
                                if seat.get('execution') != {'attempted_steps': 40, 'verified_steps': 40,
                                        'all_points_at_socket': True, 'zero_length_sections': 10, 'hidden_sections': 10,
                                        'head_at_socket': True, 'head_retains_outward_frame': True}:
                                    raise RuntimeError('Seated pose not verified')
                                record('CLEAR_SEAT_ONCE verified=40')
                            elif 'execution' in seat:
                                raise RuntimeError('Unexpected seating movement')
                            if extend_once:
                                if seat.get('extension') != {
                                        'status': 'completed', 'attempted_steps': 40, 'verified_steps': 40,
                                        'seated_start_verified': True, 'blueprint': {
                                            'status': 'passed', 'failure_stage': 0, 'unconfirmed_from_index': -1},
                                        'restored': dict.fromkeys(('points', 'lengths', 'visibility', 'sensor_modes',
                                                                   'full_rotations'), True)}:
                                    raise RuntimeError('Full extension not verified')
                                record('CLEAR_EXTEND_ONCE verified=40')
                            elif 'extension' in seat:
                                raise RuntimeError('Unexpected extension movement')
                        elif seat is not None:
                            raise RuntimeError('Unexpected seating preflight')
                        track_report = eye_report['eye'].get('track_preflight')
                        if check_track:
                            if (not isinstance(track_report, dict) or track_report.get('motion_authorized') is not False
                                    or track_report.get('blueprint') != {'status': 'passed', 'failure_stage': 0,
                                                                         'unconfirmed_from_index': -1}):
                                raise RuntimeError('Clear track preflight did not pass')
                            record('CLEAR_TRACK_PREFLIGHT passed')
                        elif track_report is not None:
                            raise RuntimeError('Unexpected track preflight in sweep-only diagnostic')
                        motion = eye_report['eye'].get('manual_pass')
                        if manual:
                            expected_steps = [{'from_index': i, 'returned_index': i + 1, 'accepted': True} for i in range(4)]
                            if motion != {'status': 'completed', 'attempted_steps': 4, 'verified_steps': 4, 'steps': expected_steps}:
                                raise RuntimeError('Manual pass not fully verified')
                            record('CLEAR_MANUAL_PASS verified=4')
                        elif motion is not None:
                            raise RuntimeError('Unexpected manual pass in no-motion diagnostic')
                        back = eye_report['eye'].get('reverse_pass')
                        if reverse:
                            expected_steps = [{'from_index': i, 'returned_index': i - 1, 'accepted': True}
                                              for i in range(4, 0, -1)]
                            if back != {'status': 'completed', 'attempted_steps': 4, 'verified_steps': 4,
                                        'steps': expected_steps, 'restored_points': True,
                                        'blueprint': {'status': 'passed', 'failure_stage': 0, 'unconfirmed_from_index': -1}}:
                                raise RuntimeError('Reverse pass not fully verified')
                            record('CLEAR_REVERSE_PASS verified=4 restored_points=true')
                        elif back is not None:
                            raise RuntimeError('Unexpected reverse pass')
                    if probe_mtd:
                        messages = (entry['event']['message'] for entry in row['entries'])
                        angle_tokens = [message.split()[2] for message in messages
                                        if message.startswith('Stock MTD angle=')]
                        if angle_tokens != ['angle=0', 'angle=5', 'angle=7.5', 'angle=10']:
                            raise RuntimeError('Missing, duplicate or out-of-order stock MTD samples')
                    finish()
            elif phase == 'ending' and not level.is_in_play_in_editor() and editor.get_game_world() is None:
                record('PIE_ENDED')
                shutdown()
        except Exception as exc:
            record('DRIVER_ERROR ' + repr(exc))
            if phase == 'ending':
                shutdown()
            else:
                finish()

    handle = unreal.register_slate_post_tick_callback(advance)
    unreal.EditorPythonScripting.set_keep_python_script_alive(True)


main()
