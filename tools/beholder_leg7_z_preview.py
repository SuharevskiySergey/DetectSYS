"""Opt-in editor PIE preview of the Z command. No asset writes or auto-start."""
import math
from pathlib import Path
import re
import runpy
import sys

import unreal as u


WORLD = r'/Game/ThirdPerson/UEDPIE_\d+_Lvl_ThirdPerson\.Lvl_ThirdPerson'
PREVIEW = '_beholder_leg7_z_preview'
TIMER_CLASS = '_beholder_leg7_z_timer_class'
STEP_SECONDS = .05


def _failure_reason(result, geometry):
    if result.status == 'distance_unreachable':
        return 'faile distance'
    if result.status == 'preflight_unconfirmed':
        reply = result.attempts[-1][1]
        return f'Leg7: Blueprint could not confirm clearance (stage {reply[1]}, index {reply[2]}).'
    if result.status == 'budget_exhausted':
        return 'Leg7: search budget exhausted without a confirmed route.'
    blocked = next((reply for _, reply in result.attempts if reply and reply[1] == 6), None)
    if blocked:
        detail = f' First rejected geometry: {geometry[0]}.' if geometry else ''
        return f'Leg7: route blocked at transition {blocked[2]} -> {blocked[2]-1}; no checked bypass found.{detail}'
    detail = geometry[0] if geometry else 'no candidate in this search family'
    return f'Leg7: no feasible route ({detail}).'


def _timer_class():
    cls = getattr(sys, TIMER_CLASS, None)
    if cls is not None:
        return cls

    @u.uclass()
    class BeholderLeg7ZPreviewTimer(u.ActorComponent):
        @u.ufunction()
        def AdvanceLeg7ZPreview(self):
            preview = getattr(sys, PREVIEW, None)
            if preview is not None and preview.timer_object == self:
                preview.advance()

    setattr(sys, TIMER_CLASS, BeholderLeg7ZPreviewTimer)
    return BeholderLeg7ZPreviewTimer


class _Preview:
    def __init__(self, editor, world, controller, body, leg, api):
        self.editor, self.world, self.controller = editor, world, controller
        self.body, self.leg, self.api = body, leg, api
        self.key = u.Key()
        self.key.set_editor_property('key_name', u.Name('Z'))
        self.down = controller.is_input_key_down(self.key)
        self.timer_object = u.new_object(_timer_class(), outer=controller)
        if self.timer_object is None or self.timer_object.get_world() != world:
            raise RuntimeError('Leg7: could not create a timer with the required PIE world')
        self.timer = None
        self.input_hook = None
        self.session = None
        self.keyboard = None

    def message(self, text):
        if self.editor.get_game_world() == self.world:
            u.SystemLibrary.print_string(self.controller, text, True, True, u.LinearColor(1., .7, .1, 1.), 5.)
        else:
            u.log(text)

    def stop_motion(self):
        handle, self.timer = self.timer, None
        self.session = None
        if handle is not None and self.editor.get_game_world() == self.world:
            u.SystemLibrary.clear_timer_handle(self.controller, handle)

    def close(self):
        try:
            self.stop_motion()
        finally:
            if self.input_hook is not None:
                u.unregister_slate_post_tick_callback(self.input_hook)
                self.input_hook = None
            if getattr(sys, PREVIEW, None) is self:
                delattr(sys, PREVIEW)

    def read_input(self, _delta):
        # Slate observes only the key edge and owns preview cleanup. It never
        # dispatches a movement step; the world timer alone calls advance().
        if self.editor.get_game_world() != self.world:
            self.close()
            return
        pressed = self.controller.is_input_key_down(self.key)
        previous, self.down = self.down, pressed
        if pressed and not previous:
            if self.session is not None:
                self.message('Leg7: already moving.')
                return
            try:
                self.start()
            except Exception as error:
                self.stop_motion()
                self.message(f'Leg7: {error}')

    def start(self):
        ready, count, points = self.api['_read_points'](self.leg)
        if not ready or count < 2 or len(points) != count:
            raise RuntimeError('could not read the current leg pose')
        if any(p != (0., 0., 0.) for p in points):
            self.message('Leg7: planning starts from the socket; retract with L before Z.')
            return
        target, _ = self.api['_head_target'](self.world)
        self.target = target
        count_boxes = sum(a.actor_has_tag(u.Name('Leg7StandObstacle'))
                          for a in u.GameplayStatics.get_all_actors_of_class(self.world, u.StaticMeshActor))
        params = (dict(lateral_offsets_cm=(), bounds_padding_cm=2.) if 1 <= count_boxes <= 2
                  else dict(lateral_offsets_cm=(60., 120.)))
        geometry = []
        session = self.api['Leg7StandRouteSession'](
            self.leg, self.world, axial_prefix_cm=100., max_preflights=17,
            integration_body=self.body, report_geometry=lambda _label, why, _details: geometry.append(why), **params,
        )
        if session.status != 'extension_ready':
            self.message(_failure_reason(session.search_result, geometry))
            return
        if not 1 <= session.last_verified_pose_index <= 40:
            raise RuntimeError('route is outside this preview’s 40-step limit')
        self.keyboard = self.body.get_editor_property('Leg7InputCursor')
        self.session = session
        self.timer = u.SystemLibrary.set_timer(self.timer_object, 'AdvanceLeg7ZPreview', STEP_SECONDS, True, True)
        if not u.SystemLibrary.is_timer_active_handle(self.controller, self.timer):
            raise RuntimeError('the world timer did not start')
        self.message('Leg7: route confirmed; moving to the contour.')

    def advance(self):
        session = self.session
        if session is None:
            return
        try:
            if self.editor.get_game_world() != self.world:
                self.close()
                return
            if self.body.get_editor_property('Leg7InputCursor') != self.keyboard:
                raise RuntimeError('K/L changed the pose; no further animation steps were sent')
            index = session.last_verified_pose_index
            result = session.step_extension()
            if result == (False, index):
                raise RuntimeError(f'Blueprint refused transition {index} -> {index-1}')
            if result != (True, index-1):
                raise RuntimeError(f'unexpected Blueprint response {result!r}')
            if session.status == 'extended':
                mount = self.leg.get_editor_property('HeadMount').get_world_transform()
                goal = self.target.get_actor_transform()
                forward = u.MathLibrary.quat_rotate_vector
                pos_error = (mount.translation-goal.translation).length()
                axis_error = (forward(mount.rotation, u.Vector(0, 0, 1))
                              - forward(goal.rotation, u.Vector(1, 0, 0))).length()
                if not math.isfinite(pos_error+axis_error) or pos_error >= .001 or axis_error >= 1e-6:
                    raise RuntimeError('end pose does not match the contour center or forward axis')
                self.stop_motion()
                self.message('Leg7: contour reached.')
        except Exception as error:
            self.stop_motion()
            self.message(f'Leg7 stopped: {error}')


def _arm_historical_preview():
    editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
    world = editor.get_game_world()
    if world is None or not re.fullmatch(WORLD, world.get_path_name()):
        raise RuntimeError('Start Play on the original Lvl_ThirdPerson before arming Z')
    if getattr(sys, PREVIEW, None) is not None:
        raise RuntimeError('Z preview is already armed')
    console_session = getattr(sys, '_beholder_leg7_route_console_session', None)
    if console_session and console_session[0] == world and console_session[1].status not in ('seated', 'unavailable'):
        raise RuntimeError('Close the existing console route session before arming the Z preview')
    gs = u.GameplayStatics.get_game_state(world)
    controller = u.GameplayStatics.get_player_controller(world, 0)
    if not gs or not gs.has_begun_play() or not controller or not controller.is_local_controller():
        raise RuntimeError('The local Play session is not ready')
    api = runpy.run_path(str(Path(__file__).with_name('beholder_point_chain_unreal_extension.py')))
    cls = u.load_class(None, api['INTEGRATION_BODY'])
    if cls is None:
        raise RuntimeError('Missing Leg7 body class')
    bodies = tuple(a for a in u.GameplayStatics.get_all_actors_of_class(world, cls)
                   if a.get_class() == cls and a.actor_has_tag(u.Name(api['THIRD_PERSON_BODY_TAG'])))
    if len(bodies) != 1:
        raise RuntimeError('Expected exactly one tagged Leg7 working body')
    body = bodies[0]
    slot = body.get_editor_property('Leg7')
    leg = slot.get_editor_property('child_actor') if slot else None
    api['_stand_snapshot'](leg, world, seated=False, integration_body=body)[2]()
    preview = _Preview(editor, world, controller, body, leg, api)
    setattr(sys, PREVIEW, preview)
    try:
        preview.input_hook = u.register_slate_post_tick_callback(preview.read_input)
        preview.message('Leg7: Z preview ready. When seated, press Z to move to the contour.')
    except Exception:
        preview.close()
        raise


def arm():
    """Retain the historical preview for diagnosis, not as a runnable entry point."""
    raise RuntimeError('Leg7 Z Python preview is disabled after an editor crash at PIE shutdown. '
                       'Use the native Blueprint playback path when it is available.')


if __name__ == '__main__':
    folder = str(Path(__file__).resolve().parent)
    sys.path.insert(0, folder)
    try:
        arm()
    finally:
        sys.path.remove(folder)
