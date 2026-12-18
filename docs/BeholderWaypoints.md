# Body motion and surface routes (UE 5.9)

The native planner uses the existing `RequestNavigate` interface. A travel
limit above 20 cm selects the continuous ground gait. The default 80 cm
is a ceiling on travel, not a promise that a leg can reach an 80 cm gap.
`BeholderAutoSurface` specifies a body-centre destination. To request a
particular terminal face use `BeholderSurface` and point the target's
local +Z away from the supporting material. A wall or ceiling still needs
`BeholderPierce=<strength>` on its collision component.

## Crossing a raised block (v17)

On a straight ground approach with a travel limit above 20 cm, `CrossLedge`
looks for a rectangular obstacle with two nearly perpendicular faces and
a horizontal top on the same collision component. The front and back
edges are measured along the actual direction of travel. The ordinary
12 cm lift limit still applies to ordinary steps. This separate manoeuvre
considers heights above 12 through 65 cm and depths 80–150 cm, with
room to regain the normal stance on level ground beyond the far edge.
Those are search bounds, not a guarantee of passage. The approach must
be square to the obstacle, with the four lower feet in normal spread.

Ten pairs of foot targets are checked before movement. Each foot moves
on its own, with the other three loaded. The forefeet land on the top,
the body rises, the hind feet join them, then the sequence extends onto
the lower ground on the far side. A claw lifts clear before travelling
across the edge. Body transfers use all four supports and slow down if
their planned acceleration exceeds 240 cm/s² or balance fails. The whole
sequence is swept before execution. All planned landings are rechecked
live; a lost patch stops this multi-landing plan at the accepted pose.
The vertical faces need no piercing tags because no foot loads them.

## Automatic crouch on the ground (v16)

An ordinary destination is sufficient. The navigator sweeps a sphere
3 cm larger than the shell along up to 600 cm of the intended path. The
test starts at the normal walking height even when the current pose is
lower. A second sweep checks whether the obstruction can be passed low;
if so, a binary search chooses a whole-centimetre drop. The maximum is
45 cm, reduced if necessary to reserve at least 6 cm below the shell
relative to the highest planted foot. This is a planning margin, not a
guaranteed minimum clearance of every animated part.

The Beholder brakes on approach and uses the cautious pace in the low
passage. It lowers on the move when space permits, or holds all four
feet while lowering at a close entrance. It keeps the drop until the
upright sweep clears, including the trailing edge. A goal under the
obstruction can be reached while crouched. A blocked upright **and**
low sweep triggers bypass search on the normal long-step route.

The shell and all sockets move together. The leg solver keeps planted
heads in world space. During vertical easing the horizontal support
equation uses `g + acceleration.z` and the current centre height above
the contact plane. The normal force sum in body weights is now
`1 + acceleration.z/980`. The same swept-pose, joint, grip, friction
and moment checks apply. The planner does not shrink the collision
shape or change the level geometry to fit a passage.

## Continuous steps

`GaitDrive::FStride` builds a speed envelope from the preceding cycle,
the requested speed and the distance available to brake. The nominal
acceleration and braking rates are 240 and 300 cm/s². Each interval has
duration `2 ds / (v0 + v1)`. The support preview uses unequal time steps
and a curved reference tangent from the incoming direction. It projects
the requested centre of pressure into the current support triangle,
solves the tridiagonal system, then checks the resulting forces, friction
and moments. These are planned speeds and accelerations; the solver can
lengthen a cycle to respect the joint-rate limits.

The lower legs' vertical reactions are averaged over a window around
each sample. The difference from equal loading drives a bend in each
chain and a lean towards the supporting legs. A change of direction
adds banking. The envelope returns to neutral at the cycle seam. The
planner rotates the actual body around the shell centre, so all eight
socket transforms follow. It solves back from the planted head's world
orientation to the last section in the rotated root frame. Tilting the
shell must not drag the closed claw across the ground.

## Path selection and loss of support

`GaitWaypoints.h` searches a graph of centre positions and surface
normals. Tangential travel and a change of supporting face are separate
edges. A floor-to-ceiling inversion requires an intermediate wall.
Each candidate has a shell sweep, support probes and a static balance
test. The graph is a coarse guide. Only the next segment is converted
to independent contact targets, solved and swept in full. Search uses
40 cm cells and a limit of 384 expansions per search; the ground
obstruction lookout extends up to 600 cm. This is local planning, not
an exhaustive search over a level or arbitrary curved geometry.

For a gap, each foot searches along the route on either side of its
usual landing. The four positions need not advance the same distance.
Reach, clearance, a stable support triangle and the original movement
limits still apply. A loaded claw cannot be supported by empty space.

If an intended landing disappears, the planner tries nearby patches
along the surface tangents, reshapes the remaining swing and checks
the revised motions before using them. Losing a planted contact is
different: the body must be able to hold still on the other three
legs before replanting. The planner never transfers a second foot
during a swing. If it cannot establish a safe replacement, motion
stops at the last accepted pose.

## PIE evidence

An isolated Win64 UE 5.9 editor opened a copied `Lvl_ThirdPerson` with
`-NullRHI`. The test driver used transient geometry and sampled the game
world after Slate ticks. `tools/review_beholder_surface.py` checks loaded
claw landmarks, reaction sums, support friction and moments against the
recorded contacts. These runs measure movement, not rendered FPS.

### Installed v17c, 19 December 2026

`bp+Pawn4` is saved at (3490,190,1240), scale (1.0625,10.0625,2.5).
Its top is 55 cm above the road and 106.25 cm deep. The main editor
demo recorded all four contacts on top at X=3490, centre Z=1470,
and returned to Z=1415 beyond the block. It continued to X=3872.74
with valid stance and folded upper legs before test cutoff. The reviewer
checked 848 loaded contacts. Peak lateral displacement was 14.7 cm.
The crossing segment including preflight took about 50 game seconds
in this background editor run (`Saved/Ledge17_placed_road_eccb94a01056432fb7c76a486134467a.json`).

The isolated demo in `Saved/Ledge17_placed_076b0086f3d64babbe6a59041899bd2a.json`
ran from X=3200 to X=5782.31. It completed 20 transfers over the block
in about 40 game seconds including preflight, then crouched 44 cm under
the tilted slab and rose again. The reviewer checked 22,024 loaded
contacts. The other four cases with this suffix covered a 31×90 and a
60×135 cm block (height × depth), the earlier 5 cm step, and removal
of the block during a swing (stopped with invalid stance, preserving body,
head mounts and 328 points). Scripts, logs and hashes are archived under
`Saved/Ledge17_076b0086f3d64babbe6a59041899bd2a/`.

### Installed v16b, 19 December 2026

The saved `BP_ObjectToSearch6` is now at (5300,240,1510). The placed
demo in the copied level ran from its normal start at X=3200 through
the tilted slab to X=5781.59 with the original distant goal. The shell
centre dropped from 105 to 61 cm above the road, then returned to
105 cm by X≈5615. The minimum sampled shell clearance was 3.11 cm
at X=5508.36, measured from the shell bounds sphere to the oriented
cube using its live world axes and scale. This is a sample minimum,
not a continuous bound on all meshes. The reviewer checked 9,231
loaded contacts (`Saved/Duck16_demo_53878769a4b9451bbed1a793138a24c8.json`).

The main editor recording `Duck16_placed_road_b7049f47b6c74f128c075f1f9e3399d4`
ended during PIE teardown at X=5450.26 with the full 44 cm drop, still
moving. Only the copied-level run above verified the exit from a normal
demo start. The editor later showed an unsaved edit to `bp+Pawn4`;
the copy used the saved version.

`Saved/Duck16_1939906f03a24db599e3254dc594fba0/` holds the scripts,
logs and installation hashes. The five isolated receipts with that
suffix passed: `user` (X=4770→5800 under the saved slab), `duck`
(118 cm passage, 40 cm drop on the move), `short` (close entrance,
20 cm step limit, stopped crouched at the goal), `exit` (restored
height at a goal just outside), and `bypass` (95 cm opening, walked
around it with 125 cm peak lateral offset). The build also passed
512 arch transitions and six load cases.

### Installed v15d, 19 December 2026

`Saved/Walk15_423622e8f1264e06b7dee2857b66d289/` contains the build and
PIE logs, scenario scripts and hashes. The twelve `Walk15_<case>` JSON
receipts next to that directory share the same suffix. Nine successful
movement cases had 29,588 sampled loaded claw checks in total, maximum
residual 0.0000041 cm. The three refusal cases are separate.

| Case | Observed outcome |
| --- | --- |
| smooth | 336 cm, seven cycles. Sampled 15 cm windows at X offsets 0, 125, 321 averaged 27.4, 193.8, 51.2 cm/s. Peak tilt 2.08°. |
| turn | One target change during swing. Cycle endpoints moved from (3248,180) through (3291.83,199.57) and (3323.87,235.32) to (3376,362). One command serial, six cycles. |
| road | X=3200→4640, 45 cycles, all samples in native phase 0. |
| detour | 18 waypoints around the 240 cm block, 21 cycles, peak lateral offset 164.96 cm. |
| gap | All four feet crossed the 40 cm break; no loaded sample in the gap. |
| patch | Removed a narrow tile under the intended landing of slot 0 mid-swing; the accepted replacement was 8 cm away. Goal X=3296 reached. |
| replant | Removed the tile under loaded slot 4 during weight transfer. The body held position on three supports, replaced the lost contact 4 cm away and reached the wall goal at (3212,180,1429). |
| invert | Single floor→ceiling request via wall, three segments, 42.2 game seconds. |
| auto | A single target 60 cm higher selected a wall; four segments, 55.8 game seconds. |
| weak, loss, target | Weak attachment refused before movement. Floor removal and changing a fixed goal held the body, head mounts and 328 points from the event. |

v15c had replanted but stopped on the first substep of a small finishing
shift. v15d uses cubic easing for short body shifts and splits short final
ground remainders over two cycles. The v15d arch/load check is
`Saved/GaitArchParity_934c1d74d37245a9b0adb46c4d3f13d0.json`.

After installation, the **placed demonstration** in the main editor
advanced to X=4605.03, passing the 5 cm riser and narrowing. At the
test cutoff it was still moving with a valid stance and folded upper legs.
The existing driver named the receipt
`Saved/Drive14_road_5d216a5d8fef40cb8aa1ce9aa721f333.json` (1425 checked
contacts). The separately saved `BP_ObjectToSearch6` at X=6490 is beyond
this run. No map save was needed for the temporary scenarios.

### Earlier development run

`Saved/Walk15_<case>_8f8276823ae343079dba9a738add2ef5.json` (v15b):

* `smooth`: 336 cm in seven cycles under one command serial. First
  15 cm averaged 28 cm/s, 125–140 cm averaged 199 cm/s and the final
  15 cm averaged 56 cm/s (sampled crossing times). Peak lean 2.08°.
* `gap`: 40 cm of missing floor at X=3316–3356. Rear feet crossed
  from 3311 to 3359, front feet from approximately 3305 to 3359.
  849 loaded landmarks checked. No sampled support point in the gap.
* `detour`: a 32 × 52 × 240 cm block at X=3400, Y=180. The graph
  chose 18 waypoints. The body reached X=3640, Y=180 after 21 segments
  with 164.96 cm maximum lateral displacement, 2378 landmark checks.
* `invert`: a single ceiling request, intermediate wall selected by the
  planner, three segments and 9492 checks. `auto`: one automatic goal
  60 cm above the starting centre, four segments and 11887 checks.
* `patch`: removing a full-width strip invalidated both rear landing
  targets. The motion stopped. This was not a successful replacement.
