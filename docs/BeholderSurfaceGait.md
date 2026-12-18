# Surface gait (UE 5.9)

For the continuous drive, speed controls and the extended travel limit
see [BeholderDrive.md](BeholderDrive.md). For v15 automatic intermediate
faces and replacement landings see [BeholderWaypoints.md](BeholderWaypoints.md).
The instructions and measurements below are for v13.

`BP_BeholderNavigator.AdvanceNavigation` consults `AdvanceSurfaceGait`
before ordinary route search. On the road, a sweep through the next four
foot placements looks for tall obstacles. Each lower slot evaluates its
own ground hits, future clearance and distance from its resting spread.
The original rolling gait handles short-step requests. The placement model
uses the current 0.25-scale demo dimensions in world centimetres.

## Surface targets

1. Put the actor tag `BeholderAutoSurface` on a target point. Use its world
   position for the requested **body center**. The navigator scans 26
   directions from the predicted center. It ranks hit normals by clearance,
   alignment with travel along the surface and change from the current up
   vector. Each foot needs a distinct reachable contact. To specify the
   face instead, use `BeholderSurface` and orient the target's local +Z
   away from the intended support surface. For a wall ahead along +X,
   use −X. For the ceiling use −Z.
2. Add the **component tag** `BeholderPierce=3` on a solid, stationary
   collision component that claws can penetrate. The number is the
   capacity of one puncture in units of body weight. Only 80% is usable.
   Ordinary surfaces with no such property cannot hold a hanging claw.
3. Call `RequestNavigate` on the existing navigator. For an inside corner,
   first approach the junction, then request the new face with the body
   within reach of both planes. Use a wall waypoint between floor and
   ceiling. The ordinary green marker has no surface tag.

`SurfaceContacts` returns four entries in slot order 0/2/4/6, the moving
slot (−1 if none) and the accepted cursor. The swinging entry carries no
load. Use `Reactions` for the force vectors; `FootShares` displays their
normalized magnitudes. Ordinary `ReadFootContact` still means ground
contact, not a wall grip.

The load calculation balances gravity and all three moments about the
shell. Unanchored contact requires compression with a friction cone.
Penetrable material requires a local patch, backing depth and a bounded
reaction. A puncture is kinematic (0.8 cm), not a simulation of material
failure. Rotating the local support frame does not rotate gravity.

## Execution

The navigator owns the active route and the body's command serial.
Each v13 surface segment has four 32-sample weight transfers, four 96-sample swings
and a 32-sample settling move. The order is chosen again against the
resulting contact set after each predicted landing. The shell follows
the root; sockets keep their relative transforms. Changes in terminal
orientation rotate the closed claw landmark and last link together.
`GaitSurface::Arch` shares the Hermite curve and bidirectional length
projection with `FitWalkingArch`. Ground and corner moves share the same
section commit, snapshot, skin and collision routines.

All 544 transitions are checked before motion, including shell, chain,
eyes, angular speed, self and peer clearance. Collision preflight yields
after a 4 ms soft budget per call. The navigator checks current contacts,
intended landings, command stamps, target and pose before committing a
sample. A missed check stops the command. The old pose is captured before
publication for rollback. A stop in mid-swing does not latch the predicted
contact or automatically restart the interrupted transfer.

## Verification, 18 December 2026

UE 5.9 Win64, `stride59_v13f`. `BP_BeholderEight` and
`BP_BeholderNavigator` compiled, saved and read back. Graphs and local
PIE drivers: `Saved/Surface13_ed8ff61d1a574419a2352ec65d201c1f`.
The first builds required Kismet and actor declarations. Earlier trials
revealed two problems: scoring only the first clamped lateral step did not
distinguish wider maneuvers, and near-pole quaternion conversions snapped
the head rotation. Future probes now continue the inward adjustment, and
terminal rotations use matrix extraction and exact component publication.

* `Saved/GaitArchParity_14c637a30dfe42068e00f9dc3811541c.json`: isolated
  512 arch transitions and six load checks, including insufficient grip
  and degenerate contacts.
* `Saved/Field13_auto_d1b8dc8c215c4f648f9a8c863e8057a0.json`: PIE on
  `Lvl_ThirdPerson`, temporary pierceable wall and ceiling, four successive
  center targets with unchanged target orientation. Floor to wall (+12 X,
  +14 Z), +16 Z on the wall, wall to ceiling (−10 X, +8 Z), −16 X on
  the ceiling. 65 samples included supports on two faces. All four upper
  limbs remained folded. `python tools/review_beholder_surface.py <receipt>`
  checked 732 loaded claw landmarks (mesh bone transforms and the same
  calibrated vertices as `LowestClaw`), maximum error 4.16e-7 cm relative
  to contact plus embed depth. This is sampled kinematic evidence.
* `Saved/Field13_road_d009d5ffc63e4beda73b4ab26c98a00d.json`: PIE starting
  from a temporary relocation to X 4120, ordinary target, 8 segments to
  X 4279.999 beyond the previous stop at X 4223.95; 855 landmark checks.
  Before automatic face selection and stationary-link reuse, v13e
  `Saved/Field13_road_1c97f87794cf49e29a3834bc98858975.json` continued
  from X 4120 to 4660, 28 segments. Slots 4 then 0 narrowed by 56 cm
  on the obstructed side and returned to their original spread. The
  navigator resumed ordinary gait. This was a local passage test, not
  traversal of the entire long road.
* `Saved/Field13_loss_cd7cea304daf4d4bb9215ffd295fa288.json` and
  `Saved/Field13_target_bfe4bd85b1d449969f456c9ede9148ce.json`: floor
  disabled or target moved at cursor 34 during slot 4 swing. Body, heads
  and all 328 points held. v13e `Field13_plain_b711cd*` and
  `Field13_weak_079009*` refused unmarked and strength-0.1 walls.

The spatial phase uses a local horizon, not a global 3D route finder.
It does not model hooking unmarked edges, moving supports, failure of
individual claws or dynamic falls. Spatial stance is quasi-static, with
the shell as mass center. The automatic phase chooses a support face per
segment, with mixed contacts during transfers. Rendered performance for
this phase has not been measured; v12 frame statistics do not cover it.
