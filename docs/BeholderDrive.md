# Continuous ground gait (UE 5.9)

For the subsequent v15 stride timing, turning, support recovery and
multi-face route search see [BeholderWaypoints.md](BeholderWaypoints.md).
Timing and performance measurements on this page describe v14.

`BP_BeholderNavigator.RequestNavigate` takes a travel limit in cm. Values
2–20 retain the short-step path. Above 20, up to 80, the navigator can
also plan a longer cycle. The search grid and the short-step executor
still have a 20 cm maximum. `RequestHunt` and the placed demo request 80.

Use **Ctrl+0–4** for the navigator modes below. **Ctrl+5** selects mode 4
with a ×5 rate request. Plain digits select [stands](BeholderWaypoints.md#play-controls).

| Pace | Request | Target cm/s | Preferred cycle cm |
| --- | --- | ---: | ---: |
| 0 | Automatic | selected per cycle | selected per cycle |
| 1 | Cautious | 30 | 32 |
| 2 | Normal | 100 | 40 |
| 3 | Fast | 200 | 48 |
| 4 | Pursuit | 350 | 52 |

The numbers are controller inputs. The HUD shows the requested setting,
the **accepted** mode and actual travel of the body per game second over
a window of at least 250 ms. A change takes effect at a safe cycle boundary.
`Ctrl+4` selects a pace; `RequestHunt` selects a moving target. A mode change
does not switch targets or possess the Beholder.

## Contact planning

On a flat stretch the four lower legs advance one at a time, hind then
fore on each side. The planner projects each nominal centre of pressure
into the remaining triangle with a 6.5% minimum share per foot. Between
the two specified cycle endpoints it solves
`centre - height / 980 * acceleration = pressure` by tridiagonal elimination.
Acceleration comes from the second difference of the resulting positions.
This is a constant-height preview model; the root is driven kinematically.
The reaction through the body includes the horizontal inertial term.
Friction, compression and moment checks precede movement.

Root and foot motion share a timeline. Each pose is built from the initial
chain, with the contact end pinned in world space. A pair of smooth,
opposing bends lets the 38 interior links trade length. The first and
terminal sections keep their directions. An absolute Hermite arch is the
fallback if a telescoping cycle cannot fit. If adjacent links need more angular travel than
the driver's rate permits, the planner increases the duration and solves
the support trajectory again. The next cycle is forecast from the predicted
end pose. Its sweeps run incrementally while the current one executes.
Before reuse it must match the live driver, target, root, chain and contacts.
Every swept transition is checked again during playback. Several checked
substeps can share a single mesh update, stopping at each touchdown.

For a short riser (up to 6 cm) the foot withdraws vertically, moves over
the edge, then lowers. The planner projects the contacts along their
reaction lines onto a common height for load allocation, then verifies
the moment about the shell using the **actual** heights. A foothold near
a tall obstruction goes through the independent placement search. The
navigation grid remains available for bypasses when there is no usable
direct ground cycle.

With an untagged target more than 12 cm above the body, the planner
also looks for a reachable climbable face. The target is a body-centre
waypoint in this case. Material grip and backing are still required. The
explicit controls for surface transitions are described in
[BeholderSurfaceGait.md](BeholderSurfaceGait.md).

`SurfaceContacts` reports reactions in body weights; on dynamic poses
their sum is `(0,0,1) + DriveAcceleration(Body)/980`. This is the
acceleration of the **planned** motion, not a sensor reading. Playback
can fall behind under throttling. The gait holds the last accepted pose
on a live refusal; this is not a simulation of the subsequent fall.

## Running the demo

Open `Lvl_ThirdPerson` and press **Play → T** for the
[walking course](BeholderWaypoints.md#walking-course-ue-59).
**C** toggles the spectator, **Backspace** returns to the arena.

### Historical placed demo

The initial reach to the four support targets is a separate operation:
the speed controls apply after `EngageStance`. The demonstration navigates
from X=3200 towards the green marker at X=2001457. There is no stop at
128 completed segments. The separate pursuit redirect and local planning
failure counts still apply. The destination is about 20 km away; the
measurements here cover the beginning of that route.

The 5 cm riser is `bp+Pawn4`. The approach to `BP_ObjectToSearch8` uses
a 100 cm corridor sweep and a search of up to nine lateral offsets per
foot (22 cm maximum correction per cycle). Long steps resume after the
stance opens up. The nominal spread, height and reach policy are tuned to
the placed 0.25-scale actor. Speed is limited by geometry, reach, angular
speed, contact capacity and available frame time. The short-step path and
corner transfers have their own timings.

## Measurements (Win64, UE 5.9)

From the project root, `python tools/profile_beholder_game.py --keys`
runs the rendered map at 1280×720 in a separate `-game` process. The
non-shipping profile holds Ctrl and injects the number-row sequence `1,2,3,4,0` through
the local player controller after X=4700. `requested` records input and
`pace` the current navigation mode. This exercises the game input handler,
not a physical keyboard. Add `--hud` for one screenshot after the timed
sequence. For a matching offline summary use `--csv <file> --hud`.

The CSV reports game-frame time, not GPU time or a guarantee for a different
camera or machine. For steady-state forward speeds, use the distance between
complete cycle boundaries of a single command, excluding the entry cycle.
`surface path cm/s` also counts lateral motion. `clock_ms` measures the
older walk pump; the surface gait runs from the navigator. Subtimers are
nested and must not be added together.

### Reference version: stride59_v14j, 18 December 2026

The native section path uses the captured `BP_BeholderSection` endpoint
and contact-sensor contract. Reflection fields are resolved per limb,
not held across ticks. A folded chain with both endpoints at the socket
has no extended cylinders; its eye is still swept and all 41 points
enter peer checks. For extended limbs, an enclosing box can reject empty
space; possible hits retain the capsule checks. Preview work is divided
over the remaining frames with a soft 2 ms sweep budget. Changing the
requested pace, including returning to automatic, invalidates a forecast
for the old request. Touchdown reactions carry through the handoff.

`Saved/GaitProfile_CB3734BA4B68787FA6904EB3814B3006.csv`, `--keys`,
rendered **without** a screenshot. All five simulated changes were received.
The placed demo passed 132 segments and advanced from X=3200 to X=8827.21,
with no sampled backwards X motion or fallback to the grid. The profile
ended while the long route was still active. Average forward speed including
the riser, constriction and mode changes was 108.35 cm/s.

| Segment | Complete cycles after entry | Forward cm/s | Mean FPS |
|---|---:|---:|---:|
| Automatic, constriction | 20 | 29.99 | 72.06 |
| 1 | 3 | 29.97 | 72.43 |
| 2 | 9 | 99.74 | 73.70 |
| 3 | 19 | 200.15 | 68.03 |
| 4 | 30 | 349.56 | 69.69 |
| 0, open road | 15 | 199.54 | 68.18 |

Initial deployment took until game time 8.549 s. First body displacement
followed 55.8 ms after gait activation; maximum gap between movements
48.3 ms. Active frames: 71.20 mean FPS, p95 17.78 ms, maximum 41.42 ms,
348 of 3697 frames over 16.67 ms. **Not a stable 60 FPS.** `surface_ms`
measures synchronous native navigation including preview, validation and
publication: mean 2.75 ms, p95 4.00 ms, maximum 15.32 ms. Background PIE
and wall/ceiling transfers are not represented by these FPS figures.

Local evidence under `Saved/`:

* `Drive14_37bede739c854e39b34d04415e475e82/`: live graph readback,
  SHA-256 manifest and local drivers. Navigator `RequestNavigate` and
  `RequestHunt` and demo `AdvanceDemo` match the saved graph exports.
  `GaitArchParity_aef1b5b08ae24e5292204a5bc5ff7641.json` checked 512 arch
  transitions and six surface loads in isolation.
* PIE `Drive14_road_4adf480c74c84967b1950767d3c55621.json`: X=3200→4602.37,
  loaded heights 1310→1315→1310, 56 cm inward correction then full spread.
  `Scenario14_modes_da6f3cd675874978895d8f28c3379baa.json`: four successive
  `RequestHunt` commands on temporary stationary goals, finishing at X=3544.
* `Scenario14_auto_724c3fa79db344b09727a41bb54c3ce9.json`: floor→wall,
  +16 Z, wall→ceiling, −16 X. `tools/review_beholder_surface.py` checked
  1424 road, 293 mode and 696 spatial loaded claw landmarks against the
  contacts, reaction sums and moments. Maximum sampled claw residual
  1.40e−6 cm. Only slots 0/2/4/6 moved. This measures calibrated landmarks
  from bone transforms, not continuous GPU geometry.
* `Drive14_loss_8c3b3d0812434eacaf2dcc5234b3d921.json`,
  `Scenario14_target_03629a5dccd94b3dae1bf5d323fd185e.json` and
  `Drive14_upper_305f096bc23240a9bf396e9a90257c67.json`: removing the floor,
  moving the temporary target, or introducing a 1 cm cube at a folded
  upper eye stopped motion during the first swing. Body, lower head mounts
  and all 328 points held their sampled poses. The cube center was
  53.75 cm from the shell center and 6.05 cm from the 6.25 cm eye center.
* Earlier v14f trials `Scenario14_step_fa39bf15bb614866b9513aebaa3d44e6`,
  `Scenario14_wall_199102282e8d466ca8f2df71bc447088` and
  `Scenario14_climb_4e5eeb2ddfc949929647a24fefd12c11` reached their
  respective targets with a 6 cm obstacle, a 40 cm barrier (20.37 cm
  sampled lateral excursion), and a raised untagged goal at a pierceable wall.

### Earlier road and HUD check

`stride59_v14i`, `Saved/GaitProfile_58C8443E486ECBFC2761ECB7B7432205.csv`:
requested sequence 0→1→2→3→4→0. Before the optional screenshot, 3790
active frames, 72.99 mean FPS, p95 17.13 ms, 257 frames over 16.67 ms.
The first displacement was at game time 8.600 s, 0.0684 s after gait
activation. The largest subsequent movement gap was 0.068 s. The full
recording including the screenshot has a 0.400 s gap and 72.38 mean FPS.
The HUD is visible at bottom left in
`Saved/Screenshots/WindowsEditor/BeholderDriveHUD00000.png`.

| Segment | Complete cycles | Forward cm/s |
|---|---:|---:|
| Narrowing, X=4171.2–4571.2 | 20 | 30.01 |
| Cautious | 3 | 29.96 |
| Normal | 9 | 99.97 |
| Fast | 18 | 200.00 |
| Pursuit | 32 | 350.17 |
| Automatic after pursuit | 14 | 200.08 |

In v14d a 100 cm stretch of the constriction took 30.919 s. In v14g
the moving-body solver handled the narrowing but a 20 cm step before it
still went through the old grid, taking 6.498 s. In v14i the enlarged
lookout and forecast removed that fallback from the measured route.
The three versions ran under different background loads.
