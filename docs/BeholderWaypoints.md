# Body motion and surface routes (UE 5.9)

The native planner uses the existing `RequestNavigate` interface. A travel
limit above 20 cm selects the continuous ground gait. The default 80 cm
is a ceiling on travel, not a promise that a leg can reach an 80 cm gap.
`BeholderAutoSurface` specifies a body-centre destination. To request a
particular terminal face use `BeholderSurface` and point the target's
local +Z away from the supporting material. A wall or ceiling still needs
`BeholderPierce=<strength>` on its collision component.

## Incline with a drop at the far end (v22)

The ground navigator looks for an upward-facing slope along the approach
ray, computes its intersection with the road and leaves a flat staging
area for the front feet. Successive vertical probes test the measured
plane; a binary search refines the upper lip. Neither the level actor's
name nor its transform is a navigation input.

This manoeuvre targets a straight approach, a planar climb and a lower
landing back at road height. The planner fits the individual tripods on
both sides of the seam, along the incline and beyond the lip. It prepares
the far-side placements before loading the ramp. Each swing transfers
weight onto the other three feet. Body pitch blends into the grade and
back through level as the front feet reach down. The rear feet stay on
the incline until the front pair can bear weight beyond the lip.
The surface normal of each planted eye is independent of body pitch.
The final stance restores the original orientation and footprint.
Search bounds are a 230–650 cm horizontal run, rise up to 140 cm,
normal Z between 0.89 and 0.995 and a nearly square approach. These
are admission bounds, not guarantees of passage. The target must leave
room to finish the descent. This does not solve arbitrary terrain or
a second ramp attached at the top.

## Going around a wall (v21)

The regular long-step navigator can take a ground detour when a wall
blocks the body and neither a crossing nor a crouch fits. It looks for
an exit on the original line up to 600 cm ahead, then up to 800 cm if
necessary, without going past the commanded range. If the ground and
surface searches both fail, the navigator stops rather than taking
straight steps towards the wall.

The ground search tries two footprints, with nominal half-spans of
80 and 64 cm instead of the open stance's 105 cm. These dimensions
refer to foot centres; the claws extend farther. Each candidate checks
the four socket-relative placements, ground around each tripod, balance,
and swept space for the body, mid-leg and raised foot. A small turn
penalty discourages alternating between grid axes on the return path.
The chosen width travels with the waypoints. Turning does not rotate the
footprint independently of the body.

Each ground cycle advances at most 40 cm and corrects each foot toward
its new offset by at most 20 cm in addition to travel. The last two
waypoints try to restore the wide stance. Actual tip probes, the usual
chain, collision and load checks, and the last-landing guard still apply.
If the next edge cannot be prepared, the planner can reject its first
direction and run one new search from the supported stance to the same
exit. A failed live swing does not trigger a mid-air change of route.
This detour gait requires locally level ground and caps requested speed
at 55 cm/s. The bounded search can miss feasible paths.

## Rolling footholds and consecutive obstacles (v20)

While a ground segment runs, `Forecast` extends a chain of up to three
future cycles (12 ordinary steps). A successor starts at the predicted
touchdown with the same feet, sections, body, exit velocity, drop and
last foot. Only a swept prefix is extended. Each tick can generate one
segment or spend a soft 2 ms on a batch of sweeps. A short beat may end
before the whole window fills. A multi-landing crossing already has its
own 12 or 20 steps. Invalid predicted patches, pace changes and pursuit
retargets discard the affected preview. Handoff requires a complete
first segment and a live stance check; actual transitions are swept again.
This is local lookahead, not a search over every possible foot sequence.

`FSample::LastLanding` changes on touchdown only. Body transfers, height
changes, a stopped plan and a fresh command inherit the last accepted
foot. The ordinary gait can start on the opposite side. Station pairs
change the first lane if necessary, and surface transfers exclude the
last foot when scoring the support triangles. The sweep rejects a repeat
independently. A lost support that would require an immediate repeat
cannot start a repair swing; motion stops at the last accepted pose.

The 600 cm headroom sweep used to require one crouch depth through
both a ceiling and the next low barrier. A forward probe at 12 cm above
the road classifies the low face, including the extra reach of the
sphere's end cap. The overhead test ends before that face. This leaves
room to stand again, brake and set up a separate crossing. Full body,
eye, claw, tube and balance checks still apply.

For a square approach to a narrow, horizontal-topped barrier, the planner
tries a ground-to-ground crossing (depth 4–42 cm, height over 12 through
65 cm). Six pairs of placements bring the rear feet forward, move the
front feet across, straddle the obstacle and recover the wide stance.
Each pair moves one foot at a time. Only the four actual crossing swings
need the extra lift. The top is measured but carries no load. The wide
deck sequence below still uses the top. Neither set of search bounds
guarantees that the approach stance, reach and far bank are feasible.

## First placement and stride motion (v19)

`AdvanceGaitDeployment` starts with the four lower chains folded. The
demo's markers define the approach rays; the ground under each ray still
needs a valid tripod. The body holds its starting transform throughout
setup. All four feet extend directly from their sockets, turn and open in
air, then lower together. The 120-sample route has no loaded contacts
until the final landing. This is initialization, not a supported jump.
The surface navigator inherits the accepted stance. The v18 conversion
below remains available for callers that already have a closed stance.

During a swing, folding a claw brings its tip closer to the eye axis,
but further toward the floor. `GaitClaws::Curl` limits this extra reach
by the available lift. The pulse ends before touchdown; the loaded toe
positions and the roll of each planted eye are unchanged. The ordinary
stride introduces a moving bend between links 1 and 39, with the ridge
travelling from the socket toward the eye. Its endpoints and endpoint
tangents vanish. Higher speed increases lift and curl. The wave follows
the current arc length of the chain; short step times limit its amplitude
and reduce vertical motion of the body. That motion enters the pressure
preview before the force and moment checks.
The clock always publishes an open in-air pose before it loads a landing,
even if a long frame would otherwise skip the entire descent. This gives
the head rig a frame to consume its final angles. For the four lower
heads the runtime rig and mesh tick in `TG_PostUpdateWork`, after the
navigation timer, with the mesh dependent on the rig. Merely separating
the final two poses still allowed a stale curl while the eye descended.
The four flat-ground pace fixtures therefore check the lowest **free**
mesh-bone landmark as well as the loaded tripod positions.

## Three-point walking contacts (v18)

For a pre-existing closed-claw stance (the v18 demo), the navigator
converts one foot at a time. It unloads the foot, lifts the eye, turns the
last section toward the surface, opens the existing rim and lands. After
setup the four lower feet have 12 contact points, or nine during a swing.
On pierced surfaces it keeps the same spread during extraction and insertion.
The four upper sockets are independent. This is specific to the surface
navigator, not a new behaviour for every standalone `AimLimb` command.

`GaitClaws.h` uses the three tip landmarks and orbit axes of `BP_Lapa5_Head`
in HeadMount space. The landmarks come from the bone-local tetrahedra in
`tools/fixtures/lapa5_claw_vertices.json` transformed at zero opening
(`Saved/Tripod18_geometry_69f808fa60b74d2fbb2bffdb0ce32f75.json`).
Recalibrate if the mesh, pivot, scale relationship or rig changes.

`FitClaws` aligns local +Z with the inward normal, then sweeps the
enclosing lid sphere (radius 27 × mount scale) plus **0.2 world cm**.
The eye centre stops an additional 0.01 cm outside the limit. This
maximizes radial reach on the outward arc for a fixed orientation on a
plane. Each orbit is inverted separately, probing along the normal at
the resulting tip and correcting depth and the projected centroid.
Uneven patches can give three different angles. This is a bounded local
search, not a global optimization over all possible rolls and terrain.
An unsupported, unstable or obstructed placement must be replaced or
the route stops. Load does not change the spread.

`SurfaceContacts` still returns the four resultant locations and forces.
For an open foot the location is the centroid of the three surface hits;
it need not touch the surface itself. `ClawContacts` returns parallel arrays
of slot IDs, surface hits, normals and forces, three consecutive entries per
loaded tripod in Circle_004, Circle_003, Circle_005 order. The reaction is
split equally, preserving the moment about the body. Each patch has its
own component, transform, normal, backing and friction/capacity checks.
On a climb all three require the existing pierceable material. The 8 mm
insertion is measured from the surface; it is not subtracted from the
lid clearance. The driver publishes the angle vector through `PublishLeg7Lid`
so the existing material and skeletal controls share one command.

`tools/review_beholder_surface.py` verifies loaded bone landmarks, slip
between consecutive observations, force splitting, moments and planar
clearance. A finite raised tile under one tip cannot be extended into
an infinite plane under the eye. Use sphere overlap against the actual
geometry for such cases. These are kinematic checks, not GPU skin reads
or a contact simulation of all faces of the claw meshes.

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
test. The graph is a coarse guide. Ground segments can enter the rolling
preview; face changes are solved one segment at a time. Search uses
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

### Installed v22b, 19 December 2026

Saved only the approved external actor `bp+Pawn7`, at (7160, 50, 1350),
scale (0.265625, 15.09375, 4.375), pitch −70° (upper surface +20°).
The prior stop was at X=6715.28 after the wall. v22a refused commit
208→209 on both incline fixtures: it subdivided a 0.011 cm centring
correction between two transfers. v22b holds the actual body pose for
such small corrections and checks the new support triangle there.

Isolated UE 5.9: 512 arch transitions, six load cases and 13 PIE scenarios
passed. Receipts are `Saved/Ramp22_<trial>_<suffix>.json`:

* `33678c8388b644c9ba9afdcaf811059d`: `ramp` (20°), `gentle` (15°),
  `bank` (blocked landing stopped before climbing), `removed` (removing
  support during ascent held the accepted body, points and head poses).
* `4333d1a0acf94451ba2b253380775df2`: `side`, `change`, `sealed`, `gap`,
  `invert`, `turn`, `loss`, `target`, including expected refusals.
* `a8dcaa766752481382353b6c8e582b2b`: `placed` recorded 15,717 samples
  over the combined course. The ramp had 349.75 cm horizontal run,
  127.30 cm rise, 32 landings and 2,881 planned poses.

Main automatic Play `Ramp22_main_d11be9e04ce0473f8164e6a5ad32682c.json`
matched the copied course's 509 observed swings in order, with no immediate
repeats. The body reached +20° then −10.31° and returned to level on
12 toes at X=7511.02. Minimum sampled shell gap to the ramp was 20.66 cm.
19,998 loaded tip checks passed. Still moving at X=7651.01 when recording
ended; PIE closed, no dirty packages. Archive:
`Saved/Ramp22_a8dcaa766752481382353b6c8e582b2b/`.

### Installed v21b, 19 December 2026

Saved only the approved external actor `bp+Pawn6`, at (6390, 40, 1450),
scale (0.265625, 7.546875, 2.5). The opening runs from Y=417.34375 to
680. Previously the navigator stopped at X=6235.28. The new 32-waypoint
route starts at X=6115.28, narrows the stance before turning, crosses at
Y≈540 and rejoins Y=180 at X=6715.28.

* The isolated editor passed 512 arch transitions, six load cases and
  11 PIE scenarios. `Saved/Bypass21_placed_84501f5c07224a19ad6bddd0e1567144.json`
  reached X=6851.29 after the wide block, crouch, hurdle and bypass.
  Minimum sampled wall distances: toes 27.91 cm, shell 72.01 cm.
* `Saved/Bypass21_<trial>_c069baa62c6942eaa4854fca2298557d.json`:
  `side`, `mirror`, `change`, `sealed`, `detour`, `gap`, `invert`,
  `turn`, `loss`, `target`. Moving the wall switched the open side;
  the planner replanned from (3360, 540), narrowed to 162.49 cm and
  returned to (3880, 180). The sealed road held the initial stance at
  segment zero. In v21a it had continued forward for seven segments.
* A slow-task refusal interrupted the first main observer at X=6121.60
  (`a7af8192dc1b4863a3958fbdaa59516b`). With a completion signal from the
  post-tick observer, `Saved/Bypass21_main_14e4bd94a16d4090b4d846d5b43968a7.json`
  reached (6852.89, 180.04) still navigating. All 461 observed swings
  matched the copied road in order, without consecutive repeats. The
  loaded toe span narrowed from 244.49 to 194.49 cm and recovered.
  16,308 loaded toe checks passed; sampled wall gaps were at least
  28.46 cm for the tips and 72.02 cm for the shell. PIE ended cleanly.
  Archive: `Saved/Bypass21_84501f5c07224a19ad6bddd0e1567144/`.

### Installed v20b, 19 December 2026

The user-approved `bp+Pawn5` was saved as its own external actor at
(5970, 200, 1240), scale (0.265625, 10.0625, 2.5). The former stop
at X=5332.725 reproduced in v20a: the low sweep touched the barrier
624 cm ahead while the 600 cm classification ray missed it. Extending
the probe by the inflated shell radius fixed this boundary in v20b.

The isolated editor passed 512 arch transitions, six surface load cases
and 16 PIE scenarios. `Saved/Sight20_<case>_<suffix>.json`:

* `67d56daf0e014b00ae67173e1c6d0c85`: `placed`, `thin`, `old`, `starter`.
  The copied road reached X=6320.90, 335 observed swings with zero
  consecutive repeats. The wide deck used `46204620204646204620`, then
  `2604`. After the 44 cm crouch and recovery, the 55 cm high, 26.56 cm
  deep hurdle used `026402640264`. All 12 toes were sampled above it,
  with 13.59 cm minimum sampled vertical clearance. No contacts on top.
  71,283 loaded toe checks; minimum sampled planar lid gap 2.10 mm.
* `a0a22a2781914ec296cb5bc6613e4de4`: `walk`, `normal`, `run`, `fast`,
  `uneven`, `toe`, `invert`, `weak`, `gap`, `loss`, `target`, `turn`.
  This includes the expected controlled stops. The isolated verbose logs
  recorded completion of the third forecast, including at X=5716.725.

Main automatic Play reached the same X=6320.90 and was still navigating.
`Sight20_main_road_db8dd2465f314afbb27a648e761684f1.json` recorded
334 swings. The whole-file slip review flagged segment 1, cursor 24→36:
the RPC observer missed the entire intervening swing. The two windows
on either side passed separately. A new main Play with a post-tick
observer (`Sight20_early_e94d5693118744a38871c0079b72df4c.json`) matched
both endpoint body positions and all toe locations exactly, sampling
slot 2 at 30 and 34 with zero load and nine supporting toes. The first
two segments of this repeat and the remaining segments of the original
matched the isolated order. The missing interval in the original trace
remains unobserved. Both main Play sessions ended with no dirty packages.
Archive: `Saved/Sight20_67d56daf0e014b00ae67173e1c6d0c85/`.

### Installed v19e, 19 December 2026

`BP_BeholderGaitDemo.AdvanceDemo` calls the deployment solver until
landing, engages stance and requests navigation. `StopDemo` releases
the deployment. The Blueprint compiled and both graphs matched readback
after save (`Saved/Stride_b6001e323ab14cb980e43370533bfbeb/`).

Main PIE: `Saved/Flow19_main_road_c4d7ead8a0234535a666726e07c0bc5f.json`.
At 3.27 game seconds the first claw was already at 68.76° with 13.42 cm
remaining above the road. The first observed stance had 12 contacts at
4.27 s from Play (2.67 s from the first deployment observation). All 12
stood on the 55 cm block at X=3490. The body descended and continued to
X=3872.71 before cutoff. The review checked 2,964 loaded tips and 281
frames of lid overlaps, with no overlap and a minimum planar gap of
2.10 mm. The editor was throttled to about three samples per second.

The isolated editor passed 14 scenarios. Reports are named
`Saved/Flow19_<case>_<suffix>.json`:

* `e3de1d4ccce449489bb4f163f09d1bc6`: `placed` crossed the block,
  cleared the narrowing, lowered 44 cm under the slab and recovered
  before X=5783.10 (51,108 loaded tips). `old` cleared 5 cm. `starter`
  lost the floor while opening at sample 65; all 328 points, heads,
  angles and body held, without claiming stance.
* `419bec502f4e4ff5ac4ee20e2ca5aca9`: `walk`, `normal`, `run`, `fast`
  showed in-air curl and reopening on each foot, minimum sampled free
  tip height 1.79 mm above the floor. This is distinct from lid clearance.
  `uneven`, `toe`, `loss`, `target`, `gap`, `invert`, `weak` covered a
  1.5 cm tile, single-tip loss, floor loss, goal change, a 40 cm gap,
  floor → wall → ceiling and refusal of insufficient grip.

The first running cycle is capped at 32 cm to blend out of the standing
arch. The longer outward links take less of the extension via differential
scaling; a 38 cm fallback can keep the telescoping shape at speed. On
the flat fixtures the middle cycles ran near 30, 100 and 200 cm/s for
the first three modes. The fourth requested 350 cm/s and reached 285
cm/s over one cycle on a 528 cm route. Short holds remained (up to 56 ms
sampled after departure, including arrival). These are `-NullRHI` game
times, not rendered FPS or a guarantee of uninterrupted motion. Scripts,
logs and hashes: `Saved/Flow19_e3de1d4ccce449489bb4f163f09d1bc6/`.

### Installed v18c, 19 December 2026

In the main editor the placed demo converted all four lower feet before
departing. On the road the angles were 68.755°, 68.678°, 68.705° and the
three sides measured 30.90, 30.91, 30.87 cm. At X=3490 all 12 tips stood
on `bp+Pawn4` at Z=1365. The body descended to Z=1415 and continued to
X=3873.30 before cutoff. There were 2,658 loaded-tip checks and 253 frames
with separate 6.95 cm sphere queries at the eyelids, no overlap. Minimum
sampled planar gap: 2.10 mm. See `Saved/Grip18_main_road_418a193a318a4e8c82765f277055025e.json`.

The isolated `-NullRHI` editor passed nine scenarios:

* `330492e5809f4dcba970396613562520`: `placed` crossed the 55 cm block,
  negotiated the narrowing, ducked 44 cm under the tilted slab and stood
  up again by X=5780.51 (62,211 loaded-tip checks). `old` crossed 5 cm.
* `475e158f296a49569a2c8e34bf9dd11c`: `uneven` raised one tip 1.5 cm on
  an 8 × 8 cm tile. Its angle changed to 73.503° while its neighbours
  stayed at 68.678° and 68.705°. `toe` removed just this tile during
  another foot's swing. `loss` removed the floor and `target` moved the
  goal; all three stopped with the body, 328 points, head positions and
  angles held. `gap` crossed 40 cm. `invert` went floor → wall → ceiling
  (34,464 loaded-tip checks); `weak` refused insufficient grip.

Reports use `Saved/Grip18_<case>_<suffix>.json`; scripts, logs and
hashes are in `Saved/Grip18_330492e5809f4dcba970396613562520/`.
The first build hit the narrow passage and the exit from a puncture.
The final version reserves lateral room for the toes and extracts them
along the normal before rotating. Rendered FPS was not measured.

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
