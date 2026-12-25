"""Attach the sight component once, in a fresh StrideParity copy only."""
import json
import traceback
from pathlib import Path

import unreal as u


home = Path(u.Paths.convert_relative_path_to_full(u.Paths.project_dir())).resolve()
assert (home / 'StrideParity.uproject').is_file() and Path(__file__).resolve().parent == home
assert not u.get_editor_subsystem(u.UnrealEditorSubsystem).get_game_world()
path = '/Game/BeholderPrototype/PointChain/Independent/BP_BeholderEight'


def attach():
    bp = u.load_asset(path)
    sub = u.get_engine_subsystem(u.SubobjectDataSubsystem)
    fn = u.SubobjectDataBlueprintFunctionLibrary

    def nodes():
        handles = sub.k2_gather_subobject_data_for_blueprint(bp)
        return {str(fn.get_variable_name(fn.get_data(h))): h for h in handles}

    def template(h):
        return fn.get_object_for_blueprint(fn.get_data(h), bp)

    old = nodes()
    assert 'DetectSys' not in old and not any(isinstance(template(h), u.DetectSightComponent) for h in old.values())
    assert sum(isinstance(template(h), u.BeholderMainLid) for h in old.values()) == 6
    params = u.AddNewSubobjectParams()
    params.set_editor_property('blueprint_context', bp)
    params.set_editor_property('parent_handle', old['Shell'])
    params.set_editor_property('new_class', u.DetectSightComponent)
    handle, reason = sub.add_new_subobject(params)
    assert fn.is_handle_valid(handle), str(reason)
    assert sub.rename_subobject(handle, 'DetectSys')
    template(nodes()['DetectSys']).set_editor_property('use_beholder_eyes', True)
    u.BlueprintEditorLibrary.compile_blueprint(bp)
    new = nodes()
    assert new.keys() - old.keys() == {'DetectSys'} and not old.keys() - new.keys()
    sight = template(new['DetectSys'])
    assert isinstance(sight, u.DetectSightComponent) and sight.get_editor_property('use_beholder_eyes')
    assert template(new['Shell']).get_material(0).get_name() == 'M_BeholderSixSockets'
    assert sum(isinstance(template(h), u.BeholderMainLid) for h in new.values()) == 6
    settings = {k: sight.get_editor_property(k) for k in
                ('view_angle', 'sight_range', 'min_threshold', 'max_threshold', 'decay_per_second')}
    assert settings['view_angle'] == 120 and settings['sight_range'] == 3000
    assert u.EditorAssetLibrary.save_loaded_asset(bp, False)
    return dict(passed=True, component=sight.get_path_name(), settings=settings)


try:
    report = attach()
except Exception:
    report = dict(error=traceback.format_exc())
    u.log_error(report['error'])
(home / (tag + '.json')).write_text(json.dumps(report, indent=2))
