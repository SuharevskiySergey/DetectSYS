"""Isolated editor host: verify bindings and reject non-game-world dispatch."""
import json
import uuid
from pathlib import Path

import unreal as ue


def main():
    library = ue.BeholderGaitMathLibrary
    root = "/Game/BeholderPrototype/PointChain/"

    def defaults(name):
        return ue.get_default_object(ue.EditorAssetLibrary.load_blueprint_class(root + name))

    body = defaults("Independent/BP_BeholderEight")
    section = defaults("BP_BeholderSection")
    leg = defaults("BodyStand/BP_BeholderPointLeg_Leg7Eye")
    driver = defaults("Independent/BP_PointLimbDriver")
    for actor, fields in [
        (body, "GaitActive GaitCommandSerial BalancePhase BodyShiftDrivers BalanceSeconds BalanceFootSeconds WalkFootSeconds"),
        (leg, "RuntimePointCount bReady bAllSectionsValid Sections Points HeadMount LegRoot RuntimeDiameter"),
        (section, "LastRotation StartPoint EndPoint RuntimeMaxLength RuntimeDiameter bInitialized Cylinder"),
        (driver, "ShiftSaved Leg7Skin Leg7ZLeg NudgePoints"),
    ]:
        for name in fields.split():
            actor.get_editor_property(name)
    assert not library.start_gait_clock(body)
    assert not library.apply_body_poses(body)
    assert not library.apply_limb_pose(leg, [ue.Vector()] * 41)
    assert not library.publish_gait_skin(driver)
    assert not library.follow_gait_shell(body, [])
    assert not library.deploy_gait_sockets(body, body)[0]
    assert not library.check_live_foot(driver, 0, [], [])[0]
    assert not library.capture_gait_sections(driver)
    saved = Path(ue.Paths.convert_relative_path_to_full(ue.Paths.project_saved_dir()))
    (saved / f"GaitClockParity_{uuid.uuid4().hex}.json").write_text(json.dumps(
        dict(bindingClasses=4, editorRefusals=8, passed=True)))


if __name__ == "__main__":
    main()
