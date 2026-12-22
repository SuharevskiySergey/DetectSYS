# Body motion and surface routes (UE 5.9)

The native planner uses the existing `RequestNavigate` interface. A travel
limit above 20 cm selects the continuous ground gait. The default 80 cm
is a ceiling on travel, not a promise that a leg can reach an 80 cm gap.
`BeholderAutoSurface` specifies a body-centre destination. To request a
particular terminal face use `BeholderSurface` and point the target's
local +Z away from the supporting material. A wall or ceiling still needs
`BeholderPierce=<strength>` on its collision component.

## Rolling lane (UE 5.9)

On `Lvl_ThirdPerson`, start **Play**, focus the game viewport and press
**R**. The arena body holds its initial four-foot stance. The transient
stand has a separate body and a level track with marks every 50 cm. **C**
switches between following and free flight. **R** starts a fresh run;
**Backspace** removes the stand and restores the previous view. The console
equivalents are `beholder.Stand 10` and `beholder.Stand 0`. Stands 5–9 keep
their original shortcuts.

On the 30 m lane the default steering request takes the body to one
side of the centre stripe and back. Set `beholder.RollSteer -1` before **R**
to mirror the request, `0` for equal thrust, `1` to restore the default.
`beholder.RollGrip` sets the rolling contact's coefficient of friction
(default 0.65). `beholder.RollInvert 1` adds half a turn before stopping
on the runoff; `0` restores the normal finish. These values are sampled
when planning a new run.

`GaitRoll.inl` extends deployment for this stand only. The main iris closes
on four supports. After full closure the body begins accelerating and
rotating as it lowers. Seated eyes hand off observation as their sockets
pass over the top. The main eye selects a clear face after braking. See
[rolling vision](BeholderEyes.md#обзор-при-качении-на-стенде-r).

At 144 Hz, `GaitRollDynamics.h` integrates horizontal velocity, angular
velocity and quaternion orientation. Each stationary tripod contributes
an impulse `J` and an angular impulse `arm × J` per unit mass, with specific
inertia `0.4 R²`. The support height `h` bounds the shell and closed claws
using all four vertices of each of 24 digits, plus 2 mm clearance. The
solver accounts for changes in gravitational potential, rolling resistance
and yaw friction. The contact impulse that would remove slip is capped by
the available normal impulse times grip; residual slip carries forward.

The initial rear push is followed by alternating short and long coasts.
At each opportunity, the planner selects a rear-facing socket on each
side. It skips the stroke when the energy reserve exceeds 94% of the
target for 134 cm/s. The reserve includes gravitational potential as the
closed claws lift the centre. If energy is low, the two tripods share
the thrust, applying unequal loads to correct course.
The requested heading only changes the force split. The forward pair
brakes by absorbing the remaining energy and stays planted while the two
nearest usable rear sockets extend to the new stance. The quartet is
selected in world space, so an inverted body rises on the former upper
legs. Selection checks section readiness and excludes a limb busy with
melee; it does not simulate individual limb damage. A second pass builds
the 40-link reach and simultaneous
retraction against the integrated socket transforms. `RollMotion` reports
world velocity (cm/s), angular velocity (rad/s), slip (cm/s) and push count
during the guarded phase. `ClawContacts` resolves the reactions into toe
forces. `FootShares` reports vertical reactions in body weights during the
roll; the envelope carries the residual load. `StanceValid` returns true
when all four tripods take over.

This is a planned, swept kinematic motion with an energy model. It uses
the existing pose owner and does not turn on Chaos simulation for `Shell`.
Deployment checks the route before moving; each tick rechecks the deck,
planted toes and swept path through every intervening sample. A new obstruction
stops execution at the last accepted pose. This guard is separate from the
planned braking stroke. Arbitrary slopes, recovery from an arbitrary
orientation and autonomous selection of the next gait are outside this stand.

The R stand publishes the body and claws in the world timer phase, before
the head rigs run in `TG_PostUpdateWork`. Publishing in the post-actor
hook instead made the retracting arm carry the previous frame's digit
pose. The timer checks the current controller and stand body before use.
The rise ends with a blend of quintic and cubic easing so that even the
last 1/144 s step exceeds `SceneComponent`'s location equality threshold.

### Checking the rolling lane

`tools/native-staging/check_roll.py` runs in an isolated `StrideParity`
editor on `Lvl_ThirdPerson`. Supply a unique `tag` and a `case` in the
script preamble. Use a fixed 20 Hz game clock for `render` and `invert`
(both offscreen), `mirror`, `straight`, `slip` (grip 0.39), `screen` (occluder beyond the
finish) and `block` (PIE-only cube moved into the path), 3 Hz for `slow`.
The observer sends R, toggles C twice and uses Backspace to return. It
records one row per game time, not per Slate redraw. The rendered check
compares actual bone-tip landmarks with the commanded orbits and planted
world targets, and displacement with integrated horizontal velocity.
The slow case checks that even a frame spanning many poses
respects the terminal orientation before zero-length seating. Near closure
the planner sends the exact closed pose below 0.001 opening fraction, as
in the initial deployment: almost coincident points cannot reliably define
the eyelid plane.

To check that the feet can actually steer, form the horizontal moment
`T = sum((tip - bodyCentre) × force)` from the six loaded claw contacts.
For horizontal unit spin axis `u`, the projections `T · u` and
`T · (up × u)` measure drive/braking and signed turning respectively.
Forces are reported in body weights, so the moment is in body weights
times cm. These are the leg contributions only; ground friction and
resistance also act in the integrator.

**UE 5.9 `torqueE`, 20 Hz offscreen (2026-12-22).** At the first
rolling contact the body was 5.000 cm ahead, turning at 0.200 rad/s with
5.730° already covered and moving at 10.000 cm/s. Nine successive thrusts
alternated slots 0/2 and 5/7. Each increased both speed and spin. After the
first thrust, coasting speed stayed above 60.81 cm/s until the brakes took
over. Across 504 consecutive unloaded sample pairs, the horizontal spin
axis drifted by less than 0.01° per pair. With asymmetric pressure it
turned to +8.02° and then −8.02°. During braking on 4/6 the observed
mechanical energy fell at every sample. The final pose was 2947.597 cm
ahead and 3.212 cm off the stripe after nine turns. Independent 20 Hz
integration of velocities differed from net displacement by 4.374 cm
and from projected rotation by 5.56°. Equal thrust produced no sideways
travel over 2918.242 cm.

The normal and mirrored lateral extrema were +94.961 and −95.043 cm.
Lowering grip from 0.65 to 0.39 increased peak sampled slip from effectively
zero to 41.285 cm/s. At 3 Hz the normal run reached the same final pose.
The rendered inverted run covered 3110.169 cm and 3420.057°, finishing
on slots 1/3/5/7. Both rendered runs had a minimum seated toe gap of
0.200 cm and a maximum bone-to-command tip error of 0.00264 cm. A block
added at 172.74 cm stopped motion at 291.59 cm via the slot 4 claw sweep.
Arch parity (512 transitions, six load cases) and stands 5–9 passed.

**Main Play, installed `torqueE`.** All nine pushes, the overlap of descent
and spin, the 2947.597 cm finish, 12 tips on 0/2/4/6, restored view and
zero dummy hits matched the isolated run. Measured peak drive and braking
moments were +34.81 and −18.89 body weights × cm. The turning component
spanned −6.59 to +6.60; its sign agreed with the change in spin axis on
each steering stroke. The first editor launch ran out of temporary disk
space during shader compilation. After relocating build intermediates,
the editor loaded the verified DLL with session temp files on D:. The
initial export rejected a nested import; `torque_collect.py` recovered all
2034 samples of the completed run from memory before stopping that PIE.
See `Saved/Torque_91becf46899f4a178570933ebb4619cb/` (`summary.json`,
`samples.json`, `Rolling.svg` and isolated reports). Fixed-step runs are
checks of the motion, not rendered FPS measurements.

**Earlier straight stand, UE 5.9 `rollE` (2026-12-22).** Receipts:
`Saved/Roll_2d1916f5787e4d388c424eb0b48ada0b/`. Arch parity passed 512
transitions and six load cases. The 3 Hz and rendered 20 Hz runs both
finished at 648.486 cm, 720°, four loaded tripods and 105 cm centre height.
At 20 Hz, 10 samples showed rear drive and 13 front braking. All 328 points
were seated throughout 74 sampled coasting poses (145°–575°); minimum
clearances there were 7.854 cm for the lids and 0.200 cm for the tips.
Across all phases the minimum lid gap was 0.210 cm. The maximum sampled
bone-tip error on planted targets was 0.00142 cm; integrated distance differed
by 0.065 cm. A cube inserted at 173.47 cm of travel triggered a claw guard
at 293.19 cm. Stands 5–9 all finished. After the clean restart, main PIE
confirmed the same distance, rotation, both powered pairs, 12 final tip
contacts, restored view and zero dummy hits. The editor was left out of
Play with no dirty packages. Fixed-rate tests do not measure rendered FPS.

## Melee demo (UE 5.9)

The placed `Beholder_Gait_Demo_Controller.DemoDestination` points to
`CombatDummy_Manny`. Automatic approach and attack are paused by default.
Set `beholder.MeleeDemo 1` before Play to enable them for the arena body;
restore `beholder.MeleeDemo 0` before the next Play to return to the idle stance.
The former `Beholder_Navigation_Goal` is an unused road fixture. To run
the historical road in a test world, assign that fixture to the controller
before deployment, as in `tools/native-staging/check_arena_gait.py`.

The demo binds the selected training dummy at deployment. A nearby approach
searches for a complete ground route to a clear stance on a 220 cm radius
around the target. At rest it ranks the four upper sockets by distance to
the torso and aims the closed claws at the first visible point on the
skeletal mesh. The four lower feet carry the body. `GaitMelee.inl` builds
80 outbound poses and their reverse. The limb extends along the socket
axis, turns as a straight shaft and accelerates toward the torso. The
planner checks the entire window before moving and repeats world checks
during execution. A sweep of the closed tip (4 mm radius) on the impact
slice must hit the same actor and
identify a bone. Only then is `ApplyPointDamage` issued, once per lunge,
with 260 base damage. The target's normal zone multipliers still apply.

After impact the limb retracts. While the dummy is down, its simulated
root movement does not count against the navigator's 128 redirects.
The demo waits for it to stand before attacking again. Obstructing the
lunge cancels the hit; the return uses the already travelled section of
the path in reverse, with live checks. `HaltNavigation` stops the command
and holds the last accepted pose. The target is explicitly
assigned, without autonomous searching for other enemies.

`tools/native-staging/check_melee.py` runs in an isolated `StrideParity`
project, one session per `case` and unique `tag`. Use `render` for the
four-hit cycle and the animated claw-tip check, `block` for an obstacle
inserted during extension and removed after withdrawal, and `stop` for
an explicit halt. These tests observe the dummy's native damage counter;
they do not inject damage. The obstacle is moved only in the PIE world.

`meleeC` (2026-12-21), `Saved/Melee_c73ff86ebb65443a8153bffc0a9939ad/`:
512 arch transitions and six load cases passed. In rendered 20 Hz PIE,
slot 5 hit `spine_03` four times (740 → 480 → 220 → 0 HP), returned
to the socket after each hit and the dummy reset to 1000 HP. All 41
points were collinear at impact. The sampled `Circle_004` tip matched the
model within 0.001 cm. The mid-lunge blocker prevented damage and the
limb withdrew; two subsequent hits landed after removal. An explicit halt
held 26.72 cm extension for three seconds with zero hits.

After saving only the controller's external package and restarting,
ordinary Play reached (−219.40, 16.30, 105.00) from the placed start.
Slot 5 extended 160.62 cm and hit the torso for 260 damage. Each of
0/2/4/6 carried 25% at impact. The observer saw withdrawal and the
dummy upright at 740 HP before ending Play. The main run sampled one
hit; the full reset was verified in the isolated copy.

## Arena and training target (UE 5.9)

The placed start is **(−470, 320, 134.998)**. The old green marker is almost
20 km away and elevated relative to this floor. Outside the 800 cm local
search range an untagged order uses the ground footprint regardless of
that elevation. The narrower face search is a bypass only if the route
actually changes supporting face. If both local exits are blocked, a
long-range order can advance to a reached, checked grid cell at least
one cell closer to the exit. It brakes there and searches again. A wall
across the entire floor still ends navigation with −4 and a valid stance.
Partial travel never reports that the marker has been reached.

The old step profile on stand 6 brought links 36 and 39 closer than the
new shaft diameter. During an elevated swing `Cycle` now tests that
profile before accepting the stride. `Cruise` can then try its arch or a
shorter cycle without first abandoning continuous walking. The normal
preflight and commit checks still run. In the focused 20 Hz replay the
840 cm stair course finished in 28.35 game seconds (the first thick-shaft
build was still at 523 cm after 160 seconds of recovery steps).

`CombatDummy_Manny` at **(0, 0, 0)** has the `BeholderCombatDummy` actor
tag. At world initialization the plugin attaches `UBeholderCombatDummy`
to tagged skeletal mesh actors with a pelvis physics body. In Play, aim
the centre of the camera at Manny within 18 m. **H** applies 50 base
damage; **J** applies 400. The first visibility hit must be the target.
Both use `ApplyPointDamage`, the same entry point as the eye beam.

The hit body's zone multiplies damage: head ×2, torso ×1, arms ×0.65,
legs ×0.8. Generic damage goes to the torso. The floating display shows
HP, hit count, last zone and damage. A light strike simulates the struck
branch for 0.45 s. A hit of at least 250 after weighting drops the whole
body for 2.5 s. Recovery returns to the saved idle transform and keeps
remaining HP. At zero HP the target resets to 1000 after 4 s. Counters
last for the Play session. Recovery is a reset, not a get-up animation.

`Config/DefaultEngine.ini` sets the **project-wide** `MaxPhysicsDeltaTime`
to 0.1 s instead of 0.003 s. This is the amount of elapsed time admitted
per frame, not the solver timestep. Async Chaos remains enabled. At
20 FPS the previous cap admitted only 3 of 50 ms, so a game-time recovery
timer could expire before the first visible reaction. Below 10 FPS
physics can still lag game time.

For replay use an isolated `StrideParity` copy of the current level with
the same Config, Content and plugin, one PIE session per scenario. Set
`tag` to a unique file stem before running `tools/native-staging/check_combat_dummy.py`
or `check_arena_gait.py`. The latter takes `case` = `route`, `wall`,
`root` or `shaft`. The last two move a **PIE copy** of a cube into the
new contact layer of limb 0 and check that the next pose is refused
without advancing. Check the log for `Surface world slot 0`. The separate
`GaitSweepProbe.cpp` tests root/root and staggered root/shaft peer
clearances, including an approaching pair.

`arenaF` (2026-12-21), `Saved/Arena_8ee068f0756b4708b931b37cebaf7785/`:
512 arch transitions, six load cases, 25 peer comparisons, five tapered
checks and six invalid inputs passed. At 20 Hz the two starts (X −470
and 1360) finished at X 1681.99 and 1680 respectively, with a valid
stance at the blocked end. Both injected obstacles stopped the next
commit at the injection pose. All five stands passed independent review
(56,865 sampled tip observations). Rendered PIE confirmed the four hit
zones across five hits, two falls and recovery. In the main editor the
first observer was interrupted by a slow task and the second reached
its 110 s bound during the detour. With a longer observation window
ordinary Play continued through X 320.64, with the globe and all eight
films present, the four lower shafts measuring 7.5/5 cm, and Manny back
at 1000 HP after a lethal head hit. The full wall run was isolated.

## Socket film and visible shaft (UE 5.9)

Play and stands **5–9** use `GaitDrive::Track` to attach the effect to the
road body and each temporary stand body independently. Use **8** to see
the upper limbs deploy, brace and retract; **C** switches the camera.
The effect is generated at runtime. It requires the `BeholderGaitMath`
plugin and `/Game/BeholderPrototype/Materials/M_BeholderSocketFilm`.

`Leg7Skin` section 0 is the shaft: at scale 0.25 the visible diameter is
7.5 cm at the root, tapering over the first 25 cm to 5 cm. Section 1 is
the film: 15 rings of 36 sides, with a UV seam and a different vein
offset per socket. The cuff follows 30% of the current chain arc with a
0.15 s time constant. A shortening limit keeps it behind the returning
head. When the shaft disappears, the film remains around the seated eye.
`GaitFilm.cpp` updates it after pose commits, skipping settled poses.

`RuntimeDiameter` remains the input core (2.5 cm world diameter).
The surface gait uses the same `ShaftRadius` as the mesh for world and
peer sweeps, sampled self separation and active section sensors. Each
link uses the wider end of its taper. During a sweep the sum of minimum
preceding link lengths bounds the arc from below even during retraction.
The older joined lift, live foot and shell correction paths conservatively
bound tracked shafts by the root radius. Only the shaft is load-bearing;
the elastic socket film remains cosmetic and can flex through geometry.
The material source is
`tools/shaders/beholder_socket_film.hlsl`; the create-only material builder
and rendered gait check in `tools/native-staging` require a `StrideParity`
host. The builder must not overwrite an existing asset.

`filmA` (2026-12-21): 512 arch transitions and 6 load cases passed.
Rendered stand 8 crossed 360 cm in the isolated copy, then all four
upper shafts disappeared and the four films returned to their seats.
Main Play confirmed both diameters on all eight moving limbs on stand 8
through 30.24 cm. The placed start at (1360, 320, 104.998) still reported
−4 on the ordinary route as before installation. Local captures and
reports: `Saved/Film_film71f1dca4283a4e48835778dea0e73f02/`.

## Starting away from the original markers (v43e, UE 5.9)

The v43e Play start was **(8430, 320, 1414.997904)**. That level had
19 spheres. Older fixtures assuming 18 spheres, X2660, X3200 or X8400
require their historical staging layout. The description below v43 of
the v42 start and its performance numbers belongs to that earlier build.

`GaitStart.inl` works in world centimetres. The four lower sockets first
probe their nominal footprint, then search inward and to either side if
a corner misses. A horizontal normal alone does not identify a flat site:
the rim probes distinguish a road from a crown or thin rail. The latter
uses the contour fitter with individual digit contacts and tangent margins.

Deployment and alignment are separate. A placement-only request still
ends at the authored body transform. On the first ordinary navigation
request the desired shell centre is 105 cm above the mean of the four
measured contact centroids. A vertical phase bends the planted chains
without moving their world contacts. It must pass the load, joint and
swept-world checks before playback. Explicit surface commands have their
own destination frame.

On irregular starts or a refused ground window, the local search tries
shorter steps, lateral shifts and a narrower footprint. Each proposal must
make progress toward the goal; each leg gets its own height and contact
fit. This is bounded recovery from a stationary support set, not permission
to redirect a committed swing or skip checks for live changes. The HUD
lists physical driver slots, including both legs of a paired transfer.
The ordinary cycle reserves 2% angular headroom by stretching the clock
and repeating the preview. The live turn limit is unchanged. A sealed
route is still a refusal. A recovery from flat ground cannot initiate a
grade whose exit was rejected by the terrain planner.

### Verification

`Saved/Start43_512e1450d3f64edea5641b3c929932fa/` contains the installed
sources, previous and current DLLs, nine-actor save receipt, and results.
The v43e isolated 20 Hz observer (`tools/native-staging/check_gait_start.py`)
passed 13 cases: high, low, level, 10° incline, cylinders, steps, platform
edge, spheres, missing ground, sealed wall, narrow obstacle, long and edited.
The five irregular starts were followed for 55 cm or more, not the full
length of the surfaces. The narrow obstacle required a reduced stance and
side step; the observer followed 54 swings through X17305.57. The high
start (+50 cm, historical course) and reconstructed 19-sphere layout
(level start) reached X15100.12 in 351 and 350 observed swings. A previous
X14780 log warning alone did not establish a terminal failure.

Arch 512/load 6, eight guard and detour cases including `bank` and
`sealed`, and stands 5–9 at 12 Hz passed on v43e. The two guards had
failed on v43b because local recovery bypassed the refusal of a complete
route. The guard runner's postprocessing name collision was resolved by
checking the eight completed receipts separately. Ordinary installed PIE
`Start43_main_c3addb8b34c645718d3cc0051f4b0053` matched the 19 level-start
swings through X8652.47, 810 loaded digit observations, 2.10 mm minimum
sampled lid-to-plane clearance. No new rendered FPS benchmark.

## Variable supports and recovery (v42f, UE 5.9)

Play starts on the road at X=2660. **5–9** select the existing stands;
**C** switches the camera and **Backspace** returns to the road. The
new disturbances below are isolated PIE fixtures, not extra key bindings.
The standard editor settings and the saved level are not part of the update.

* **Support selection.** The ordinary gait uses three loaded tripods during
  transfer and four at rest. On a risky approach each upper socket probes
  its own ceiling lane, then an outward wall lane. One to four upper arms
  can join. On short gaps the planner tests a diagonal pair against the
  loss of each lower leg. `BeholderAssist` asks for all reachable reserve
  grips. Use `BeholderPierce=3` on the supporting collision components.
  When a lower bank is out of reach, free lower legs travel above the lip.
  The walker can hang entirely from the upper grips. It tests whether
  the floor alone can carry the shell before withdrawing them.
* **Paired moves.** With at least six loaded feet, a lower and an upper foot
  may move together. Both leave the force solve, both are swept, and both
  are excluded from the next beat. A failed paired trajectory can fall back
  to a single transfer during construction. `SwingSlots(Body)` returns
  the moving driver slots; `SurfaceContacts` retains its single primary
  slot for existing callers. Use `ClawContacts` for actual loaded tips.
* **Carrier motion.** Put `BeholderCarrier` on each kinematic collision
  component. During ordinary ground travel each foot, swing and landing
  moves in its own component frame. One deck carries the shell rigidly;
  separate decks move it by their mean displacement and change the limb
  shapes. Checks include stationary obstacles and relative deck sweeps.
  Use level tops, unchanged scale, up to 30°/s yaw, 6 cm/tick and 45 cm/s
  at the checked points, with mean acceleration at most 125 cm/s². These
  are rejection limits, not guaranteed operating speeds. Each foot needs
  to stay on its own deck through the cycle. This is kinematic support,
  not a Chaos simulation or a general rotating wall or ship controller.
* **Recovery.** Loss of up to four loaded tripods can trigger regripping
  or withdrawal under surviving grips. A separate vertical catch handles
  loss of all four lower contacts from a level stationary stance, with a
  coplanar terrace 3–15 cm below all twelve tips at gravity 980 cm/s².
  In flight `StanceValid` is false and no load is reported. Braking at
  0.6 g uses a stroke of depth/0.6. No safe catch means refusal.
  `PushGaitBody` accepts velocity changes of 1–90 cm/s subject to a
  checked recovery window, reach, load and collision limits. It does
  not accept pushes during carrier motion. A destination left above the
  new floor can still be unreachable after a successful catch.
* **Frame work.** Timed physical samples and contact boundaries are
  independent of mesh publication. Live checks run each tick, lookahead
  normally at most 60 Hz with immediate invalidation on traffic changes.
  Long terrain preflight uses a soft 2.4–2.5 ms slice at normal rates.
  Remote skin rings switch from 16 sides to 8 beyond 250 local diameters,
  back below 200. All 41 authored points and 40 sections remain. Use
  `tools\BeholderStands.cmd fast` for a separate 1280×720 window at
  80% internal screen percentage, without shadows or expensive effects.

### Isolated verification of v42f

`Matrix42_c12990f384224c2595c15bf917acc50f`, 20 Hz, untagged goals:
13 cases, 569 observed limb transfers including 129 simultaneous pairs.
The independent reviewer checked 103,539 loaded tip samples, friction,
grip limits, resultant force, torque and per-component slip. Largest mounted bone landmark
error: 0.00142 cm. All support counts from 3 through 8 were observed.

| Fixture | Observation |
| --- | --- |
| `mixed`, stand 8 | Floor, partial ceiling and side wall together; 21 paired moves. |
| `single`, `half`, `wall`, `triple`, `short` | Peak stance of 5, 6, 6, 7 and 6 feet respectively. |
| `chasm`, `collapse` | 370 cm break and removal of the entire near bank; hanging intervals, four feet on the far side at completion. |
| `impact`, `dual` | 60 cm/s lateral impulse, peak displacement 11.93 cm over a 1.887 s response; two lost rear tiles with slot 6 airborne. |
| `mixed`, `split`, stand 5 | 9 cm rise and 3° yaw; opposite movements of two decks (4 cm vertical separation, 2° relative yaw). |
| `drop`, stand 5 | Loss of one deck, fall 15 cm, 25 cm compression, recovery and 140 cm walk to the lower goal. |

To reproduce one case, use the isolated recorder instructions below,
set `cases=[5]`, `[8]` or `[9]` (`dual`), set `scope['layout']` to its
fixture name and insert `gait_adaptive_fixture.py` between
`gait_response_fixture.py` and `check_gait_stands.py`. Use a new output
path per run. The tests are sampled observations, not continuous
collision proofs or a guarantee for arbitrary terrain.

### Frame times on the road

On the same 467 swings from X=3200 to 7300, fixed 60 Hz NullRHI,
game-thread surface work fell from 15.41 s in v41e to 12.67 s in v42f
(−17.8% cumulative). Mean per active frame was 2.266 → 1.839 ms,
p95 4.169 → 3.007 ms and peak 14.424 → 12.414 ms. The measured skin
update averaged 0.104 → 0.062 ms. These are CPU costs, not rendered FPS.

Standalone UE 5.9 `-game`, RTX 4060, 1280×720 window, X=3200–7000,
451 swings per run. The other game was closed before these measurements.
The old v41e rendering profiles were taken under different system load;
their FPS difference cannot be attributed solely to the gait changes.

| Mode | Mean FPS | Worst rolling second | p95 / max frame (ms) | Frames over 16.67 ms |
| --- | ---: | ---: | ---: | ---: |
| Standard | 84.35 | 64.04 | 14.79 / 56.05 | 97 / 8,135 |
| `BeholderStands.cmd` | 91.91 | 68.78 | 13.53 / 53.73 | 39 / 8,788 |
| `BeholderStands.cmd fast` | 91.08 | 77.41 | 13.72 / 50.43 | 24 / 8,692 |

These windows exclude setup and late terrain. All three had individual
frames above budget. Their largest stalls near game time 61.1 s, and
further spikes near 122.2 s in the longer raw traces, coincide with
the engine's configured 61.1 s garbage collection interval.

In a separate lightweight run, the UE log confirmed incremental collection.
Enabling experimental incremental reachability and gather with 1 ms
targets reduced the longest frame to 29.16 ms, but 60 of 8,653 frames
exceeded budget, versus 39 of 8,788 on the ordinary lightweight run.
Mean / worst second: 90.49 / 67.48 FPS. The experiment was process-local;
the launcher uses the normal collector.

Use `python tools/profile_gait_frames.py Saved/GaitProfile_<id>.csv`
on the CSV from a real-time `-game -BeholderProfile` run. This summary
includes handoff frames as well as active gait frames. The default
window runs from the first X > 3200.01 to just before X ≥ 7000;
override with `--start` and `--end` for other road segments. The profile
flag exits the standalone process after 180 game seconds or demo completion.

### Regression archive

`Saved/Adaptive42_f2c53272e9ff4674bb1a1b7b5eca176d/` contains the source,
previous and installed DLLs, receipts and frame profiles. All five stands
passed at 3 and 12 Hz and the four v41 disturbances passed at 20 Hz.
The 76 historical route cases comprise 24 on v42d (traffic, random
obstacle changes, pace and curl) and 52 on v42f (guards, terrain,
deployment, rails, lost supports and two road starts). The v42f road
orders from X=3200 and X=8400 matched v41e for all 769 and 235 transfers.
The additional X=2660 run reached X=13660.11 with 813 matching transfers
at fixed 20 Hz. Arch parity passed 512 transitions and six load cases.

After installation, ordinary Play in the main UE 5.9 editor matched the
first 94 transfers from X=2660 to 3883.46, including the 55 cm step and
return to road height. `Adaptive42_main_79110194c56e45cfbd67886960007a98`
recorded 338 frames, 3,468 loaded claw observations and 2.10 mm minimum
sampled local plane clearance. PIE ended with no dirty packages.

## Autonomous gait and recovery (historical v41e, UE 5.9)

The saved `Beholder_Gait_Demo` now starts at **(2660, 180, 1414.997904)**.
Press Play for the road, **5–9** for the [interactive stands](#interactive-stands-v40f-ue-59),
**C** to switch cameras and **Backspace** to return. The X=3200 and X=8400
starts below are historical comparisons in isolated copies.

Use `RequestNavigate` as before. The ordinary road starts on four legs.
On a level approach the navigator inspects the leading foothold lanes up
to 168 cm ahead. Four consecutive missing samples 12 cm apart or separate
movable tiles can trigger the upper quartet **without a goal tag**. This
requires a pierceable ceiling at the centre and over all four upper sockets.
The braced planner fits the eight tripods independently. When the lower
footprint clears the hazard it can return to four-foot travel; release
requires a balanced lower stance. `BeholderAssist` still requests the
braced mode explicitly.

For a raised target, the navigator looks for an endpoint with room for
the whole footprint. It compares the stand-off distances to the nominal
105 cm, samples nearby walls along the approach and searches both world
axes and oblique surface tangents. Reaching the target coordinates on
the wall no longer skips a remaining transition onto the ceiling. Use
the explicit face tag above for an ambiguous destination. The search is
local (40 cm cells, 384 expansions), and a route can be refused by the
actual swing and clearance checks.

* `PushGaitBody(Body, DeltaVelocity)` is a Blueprint-callable world-space
  velocity input in cm/s. During a checked gait window it tests a transient
  displacement `v*t*(1−t/T)^3` and its inertial load, compensating chain
  positions by arc length. False means the request was refused (e.g. above
  36 cm/s, insufficient recovery time, or unsafe support). Feed impulses
  from gameplay events; the shell is kinematic.
* Put `BeholderCarrier` on the **collision component** of a kinematic
  horizontal platform. All four tripods must be on the same component.
  During ordinary walking the support frame, swing and landing plan
  translate together. Rotation, scale changes, vertical motion, movement
  above 6 cm/tick or 45 cm/s, and acceleration above 125 cm/s² are refused.
  The world goal stays fixed. Start moving the deck after deployment.
* With upper reserve, loss of one or two loaded feet removes them from
  the force solve immediately. Recovery holds the shell, lands an
  already airborne foot first and tests replacement sites and both
  orderings. Continuing requires viable loads and a fully swept recovery.

Large terrain windows (at least eight transfers) expand Hermite segments
and solve their clocks on a private worker snapshot. World traces, command
validation, preflight and pose publication stay on the game thread. A
replacement runway that needs its first samples immediately remains
synchronous. The preflight slice is a soft budget, roughly 3.7 ms at
60 Hz. Cruise lean follows filtered acceleration; the free span also
has a phase-lagged lateral wave that vanishes at the mounts.

`tools/native-staging/gait_response_fixture.py` extends the isolated
`check_gait_stands.py` recorder. It clears the navigation tags, varies the
wall angle, moves the supporting deck, injects a push and removes two
tiles. `tools/review_gait_stands.py` checks support positions in deck
coordinates, force and moment, turn completion, return to the path,
both recovered tripods and the loaded bone landmarks.

### Isolated verification

UE 5.9 Win64 v41e passed the 512 arch transitions, six load cases, all
five normal stands at 12 and 3 Hz and the following four **untagged**
navigation trials at fixed 20 Hz (`Response41_3c6a111168ab4121993e99118c0e3aee`):

| Scenario | Swings | Observed outcome |
| --- | ---: | --- |
| Horizontal carrier | 20 | Moved the deck 6 cm out and back during a 140 cm walk. No loaded tip moved ≥0.001 cm relative to the deck between samples. |
| Floor → wall → ceiling → return | 56 | Wall yaw 8°, destination 80 cm higher, returned upright to the starting position. |
| Unsupported span and push | 56 | Across 90 cm with upper feet taking up to 59.66% of vertical load; +18 cm/s lateral impulse produced 1.62 cm displacement and rejoined over 0.862 s. |
| Two rear tiles lost with slot 6 airborne | 26 | Five loaded legs held the body. Slots 0 and 2 recovered 10 cm lower. Upper contribution peaked at 83.81%. |

The four recordings contain 54,543 loaded tip observations. Largest
sampled bone-landmark error was 0.00194 cm. Two additional randomized
gap/roof layouts passed, forced bracing without grip was refused and
a second missing tile with no replacement directly underneath was
recovered by reaching sideways. These cases use temporary PIE geometry.

To reproduce the perturbed cases in a disposable editor copy, load
`Lvl_ThirdPerson` with no active PIE and run the scripts below in one
Python namespace (use the absolute tools directory and a new output path).
Use `-NullRHI -UseFixedTimeStep -FPS=20 -NoBackgroundThrottling` on the
editor process. The recorder owns the PIE session and writes after teardown.

```python
from pathlib import Path
tools = Path(r"D:\Unreaall\Detectsystemp 5.9\tools")
scope = dict(cases=[7, 8, 9, 5], isolated=True, rotate_wall=8.,
             output=str(tools.parent / "Saved" / "ResponseReplay.json"))
for name in ("gait_response_fixture.py", "check_gait_stands.py"):
    file = tools / "native-staging" / name
    exec(compile(file.read_text(), str(file), "exec"), scope)
```

Review the output with `python tools/review_gait_stands.py Saved/ResponseReplay.json`.

The X=3200 and X=8400 road runs matched all 769 and 235 swings respectively
against v40f. At 20 Hz, X=3200–13660 took 447.80 vs 441.95 game seconds;
the X=8520–13140 interval took 222.40 seconds on both. Across the v41
series the 76 route cases comprise v41c (26 terrain/guard, 16 traffic),
v41d (three shifted and three lost/redirected support cases) and v41e
(six starts, five pace/curl, 15 field/rail, two roads).

### Installed start and frame times

The additional isolated run from X=2660 reached X=13660.11 in 813 swings.
At 8 Hz the observer caught only six tips above the narrow hurdle; at 20 Hz
it observed all twelve, with 5.63 cm minimum sampled clearance. After
saving only the placed body's external actor package and loading v41e, the
main editor run `Response41_main_710649461d974827b033d1ae5aff85c4` matched
the first 94 swings through X=3883.46. All twelve tips reached the 55 cm
block and returned to road height. Across 338 samples the minimum local
plane gap was 2.10 mm. The full route was checked in the isolated copy.

| Matched route / measure | v40f | v41e |
| --- | ---: | ---: |
| Fixed 60 Hz NullRHI, 467 swings: peak surface work on game thread | 90.46 ms | 14.42 ms |
| Same, p95 / p99 | 3.61 / 10.04 ms | 4.17 / 6.12 ms |
| Same, cumulative surface work on game thread | 15.84 s | 15.41 s |
| 720p standard, 451 swings: mean / worst second | 44.3 / 12.9 FPS | 31.9 / 27.2 FPS |
| 720p lightweight, 451 swings: mean / worst second | 78.8 / 34.6 FPS | 75.8 / 35.2 FPS |
| Lightweight frames over 16.67 ms | 648 / 7255 | 511 / 7131 |

The CPU window was X=3200–7300; rendered runs covered X=3200–7000.
The timer excludes worker time. The largest game-thread gait spikes fell,
but rendered averages were lower in these runs. The v41e lightweight
frame p95 was 17.62 ms and the maximum was 68.03 ms; **60 FPS was not
sustained**. Archive: `Saved/Response41_dc8202e7c0804a1990474d89b9d82d96/`.

## Interactive stands (v40f, UE 5.9)

Start **Play** on `/Game/ThirdPerson/Lvl_ThirdPerson` and focus the game
viewport. The placed demo starts its regular road route. In standalone
PIE the top number row selects a temporary stand. Pressing the same
number again starts a fresh run. The regular body continues in the
background. No platform or extra actor is saved to the map.

| Key | Demonstration |
| --- | --- |
| 5 | 20 m straight, initially requests pace 4. Try 1–4 or 0 (auto). The bottom readout shows measured speed. |
| 6 | Three raised pads with alternating edges, 8.4 m of travel. |
| 7 | Floor → wall → ceiling → wall → floor. Watch the shell rise 80 cm and roll back upright. |
| 8 | A 90 cm gap. The four upper tripods grip the overhead beam, step with the lower feet and retract on the far deck. |
| 9 | A rear plate drops while another leg swings. Look for 18 loaded tips, then the rear foot on a deck 10 cm lower. |
| C | Switch between tracking and the free spectator at the stand. |
| Backspace | Remove the temporary stand, restore the previous view and road HUD. |

`beholder.Stand 5` through `beholder.Stand 9` and `beholder.Stand 0`
are console equivalents for selecting and closing a stand. The 0 **key**
selects automatic pace. The upper HUD counts loaded tips; it reports
game-frame cadence, which may be throttled in a background editor.

For a lighter standalone run, double-click `tools/BeholderStands.cmd`
on the UE 5.9 workstation. It launches the same level in a 1280×720
window. It uses FXAA and simpler shadows and disables dynamic GI,
reflections, motion blur, volumetric fog and clouds for this process.
Lighting and shadows will differ from normal Play. The two legacy 5.6
plugins are excluded for this launch, as in the installed editor session.

`GaitStands` spawns a separate instance of the placed body and navigator
classes, uses the ordinary socket deployment code and calls `RequestNavigate`.
The `BeholderSurface` target changes its orientation and position only
after navigation has finished on the ceiling. In a corner, the shell
rotates through the airborne phase while planted tripods keep their
world transforms. On a wall the reach also carries part of the translation.

`BeholderAssist` is an opt-in horizontal travel request from a deployed
stance. It needs overhead material with positive `BeholderPierce` capacity
at all four upper reach sites. `GaitBracing.inl` probes real footholds;
it has no stand coordinates. The internal order is lower 0/2/4/6 then
upper 1/3/5/7. `ClawContacts` reports actual socket indices, with three
forces per loaded foot. During braced travel the load solver includes
planned linear acceleration. It checks force, moment and digit capacity
again before accepting a stance. Retraction starts only after a check
that the four lower feet alone can support the shell.

For a single lost support during braced travel, the planner removes its
reaction, holds the shell, finishes an airborne landing if necessary and
searches around the lost patch for a replacement. All repair transitions
must pass preflight. With insufficient reserve, a second loss or no
reachable replacement, the motion stops. Ordinary four-foot walking
still refuses to balance on just two feet. These are kinematic and
load-feasibility checks, not a rigid-body fall simulation.

The native commit reuses self, peer and turn checks for immutable,
preflighted sample pairs. It still checks the current world, commands,
mounts and contact patches. Within one uninterrupted batch only, an
unchanged limb can reuse the previous sweep's endpoint. Other limbs use
grouped bounds and midpoint capsules. The rollback arrays are accessed
through per-pass descriptors. Skin rings share a 16-angle table; moving
the body alone does not rebuild a fully folded upper limb.

### Verification, 21 December 2026

Archive: `Saved/Brace40_f6c77f49ea2e4b33b2015ecc5e4739dc/`. The installed
editor ran the placed route from X=8400 to X=13660.13 (235 swings matching
the isolated run), then all five stands with the road demo running.
`tools/review_gait_stands.py` checked 21,000 loaded tip observations,
tripod immobility, reaction sums, moments and the return to 12 lower
contacts. Maximum sampled bone-landmark error was 0.00169 cm or less.
The swing counts (168/76/56/56/25) and order matched isolated 12 Hz PIE.
The five stands also passed at 3 Hz. Enhanced Input simulated 5–9,
restarting a stand, toggling C twice and Backspace during a run; the
original spectator location was restored. See `Keys40_*.json`.

On stand 8 the upper tripods supplied up to 59.6% of body weight in
vertical reaction. On stand 9 slot 0 lost its tile during slot 6's
swing. Six legs held the shell until slot 6 landed; slot 0 then planted
10 cm lower. Two altered gap/roof layouts passed. Removing the roof grip
prevented travel, and a second lost foot stopped the body in place.

The archive includes 512 arch transitions and six load cases. Of 76
isolated route cases, 74 ran on v40e; only `GaitStands.cpp` changed for
v40f (lighting, backdrop and camera). Both placed route lengths and the
stand checks ran on v40f. At fixed 20 Hz the complete X=3200–13660 road
kept the v39f order of 769 swings, took 443.95 → 441.95 game seconds and
spent 36.40 → 34.25 s below 5 cm/s across the three terrain segments.

On the i5-12400F / RTX 4060, fixed 60 Hz NullRHI, the same 467 transfers
at X=3200–7300 took 20.22 → 15.84 s of cumulative surface CPU time.
Paired 720p standalone runs at X=3200–7000 averaged 36.0 → 44.3 FPS,
with surface work 5.04 → 4.20 ms/frame. Performance varied: an earlier
v40f run averaged 25.0 FPS; one concurrent editor capture exceeded the
video memory budget. With the lighter launcher settings the isolated
road averaged 78.8 FPS (648/7255 frames over 16.67 ms). The first 44.23 s
of an isolated run with stand 8 active averaged 72.0 FPS (132/3184 over
budget). These are averages, not a sustained 60 FPS guarantee.

## Terrain motion and load transfer (v39f, UE 5.9)

`Synchronize` and `Scattered` reduce lateral reversals inside the measured
support bands. `Retiming` varies the local clock with body speed, filters
short changes and rechecks the resulting accelerations and reactions.
`FrameBudget` spreads the approach to a mandatory airborne or contact
pose over adjacent ticks. Recovery on grades can take up to 0.46 s.
The free head turns as a unit during the first 75% of horizontal travel;
curl and reopening follow that turn phase, including before a long descent.

`GripRisk` ranks the worst digit's friction usage under nominal vertical
load. Pipe ordering compares the improvement from moving either foot.
The scattered search weights the three remaining tripods by their
estimated load shares. `Distribute` projects the four-foot handoff onto
the feasible reaction interval. Actual per-digit pressure, friction,
resultant and moment checks apply throughout the motion.

Matched fixed 20 Hz PIE, v38c → v39f, X=3200–13660: 468.30 → 443.95
game seconds, 769 swings each. X=8520–13140 took 246.55 → 224.55 s.
Across the three complete terrain segments (174 swings), time below
5 cm/s fell from 53.30 to 36.40 s. Mean vertical reaction at first
contact fell from 15.8% to 4.5% of body weight; immediately before
liftoff it fell from 15.4% to 4.1%.

| Segment | Mean frame jerk (cm/s³) | p95 tilt rate (°/s) | Mean ready before contact (s) |
| --- | ---: | ---: | ---: |
| Ascent | 3190 → 1428 | 27.5 → 21.2 | 0.163 → 0.235 |
| Pipes | 3084 → 1560 | 24.3 → 19.1 | 0.168 → 0.233 |
| Scattered supports and descent | 4755 → 2298 | 18.6 → 17.7 | 0.208 → 0.358 |

`terrain_dynamics` differences published body positions three times at
the same fixed cadence. Differencing the planner's sampled inertial
acceleration instead gives 514 → 686, 479 → 638 and 1502 → 1420 cm/s³
respectively. Readiness requires unchanged angles and all three world
tip offsets relative to the head through contact (0.001° and 0.01 cm).
The minimum observed lead across all three segments was 0.10 s.

512 arch transitions, six loads and 70 isolated PIE cases passed,
including perturbed spheres and rails, removal of loaded and future
supports, four paces and moving obstacles. Main PIE
`Glide39_main_6fb5f55db7004c14af442f18f295fe26` matched all 235 swings
from X=8400 to 13660.13. Slot 4 averaged 61.46° on paired pipes.
Archive: `Saved/Glide39_68b619e3f06c427fa9a782c35b6a33f3/summary.json`.

## Pipe grip by foot (v38c, UE 5.9)

On the paired pipes v37c averaged 53.9° but slot 4 averaged only 37.3°
over seven landings. `FitGround` now samples the neighbouring normals
for evidence of curvature around a shared axis. On such patches it adds
±45° and ±60° to the whole-mount search, including inventory probes.
`Traverse` caches the higher required mount position of both sockets
using each track. A penalty for lift beyond the first coarse open band
discourages wide tracks too far down a pipe flank. Contact, load, clearance
and flight checks still apply to the actual placement.

The reviewer reports `headFit.paired.bySlot` and `headFit.single.bySlot`.
In ordinary Play the paired-pipe means were 61.39°, 61.56°, 61.46° and
61.69° (slots 0, 2, 4, 6); slot 4's least-open digit improved from 35.55°
to 56.95°. Its mean centre distance to the nominal barrel fell from
14.13 to 6.89 cm. All four averaged 64.34° on the single cylinder.

512 arch transitions, six loads and 14 isolated PIE cases passed:
X=8400, nine cylinder cases, three perturbed courses and X=3200 at
20 Hz. On shifted pipes the four means were 61.1–61.3°. The full route
took 468.30 game seconds vs 466.55 for v37c, both 769 swings. Main PIE
`Barrel38_main_c0c35e62a9c54dc285dd813e91ce1023` matched all 235 swings
from X=8400 through X=13660.13. Archive:
`Saved/Barrel38_8b2631ff896a406fbc3cfb48a0b1b565/summary.json`.

## Close, wide footholds (v37, UE 5.9)

`FPlan::FitGround` starts at the enclosing eyelid sweep, reserving 0.2
world cm plus 0.01 cm of numerical clearance. On an unobstructed plane
at demo scale this puts the head centre 6.96 cm above the surface.
Requiring contact fixes the three opening angles at about 68.7° there:
opening to the mechanical limit of 90° would lift the tips off the floor.

For a curved or restricted landing the solver tries the original mount
heading and turns of ±15° and ±30° around its axis. It brackets the first
feasible height band, then bisects it up to five times (0.05 cm stopping
width). It also tries the measured tripod tilt. Candidates are ranked by
height along the probe normal, then by the average of the smallest and
mean opening angles. This is a bounded local search; a lower isolated
band or a better heading between samples can be missed. The inventory
probe can stop at feasibility; actual landings go through the full fit.

Each claw still rotates in its own calibrated plane. Its rigid hull may
hit on a vertex, edge or face. The loadable-normal limits apply at the
solved contact, rather than to transient points in the angle solve. Four
additional probes per digit, 0.6 cm away in the local tangent plane,
reject marginal support near a lip. These samples do not prove a solid
disk. The flight checks cover the contoured end of a transfer in either
direction, and the terrain clock includes end-link spin as well as bend.

On a convex tripod the reactions can brace in opposite directions along
each chord, according to the difference in measured normals. Each pair
adds zero resultant and zero moment. The solver checks compression and
friction for each resulting force, falling back to equal thirds only if
those also pass. `ClawContacts` reports the same split used in planning.
The contact positions and angles remain fixed throughout loading.

`tools/review_beholder_surface.py` checks the three forces and their
moment about the foot centroid. Its `headFit` statistics count a newly
loaded tripod once, excluding mixed seams. Areas are measured on the
three world contact points. Distances are from the **centre** to the
finite box or nominal smooth cylinder/sphere. They are not eyelid gaps:
the collision meshes are faceted, and the independent sphere overlap
check is authoritative for sampled clearance.

### Comparison from X=8400 (fixed 8 Hz, isolated PIE)

Same actor pose and course. Mean values per loaded tripod, v36a → v37c.

| Surface | Placements | Opening (°) | Centre distance (cm) | Triangle area (cm²) |
| --- | ---: | ---: | ---: | ---: |
| Ramp / deck | 44 / 38 | 68.7 → 68.7 | 6.96 → 6.96 | 413 → 413 |
| Single cylinder | 24 | 27.8 → 64.4 | 16.39 → 6.79 | 104 → 387 |
| Paired cylinders | 24 | 24.9 → 53.9 | 16.77 → 9.18 | 85 → 307 |
| Spheres | 18 | 22.1 → 53.0 | 16.83 → 7.74 | 69 → 303 |
| Rails | 12 | 25.9 → 42.1 | 17.06 → 13.86 | 97 → 220 |

Both runs reached X=13660.13 after 235 swings. X=11095–13140 took
79.50 → 77.75 game seconds. The intermediate v37b clock with equal
reactions took 93.00 s. v37c used 13 spheres; the minimum rail side
margin was 0.601 cm, down from 3.883 cm with the compact grip. The
minimum inferred coplanar lid gap was 0.210 cm. All 2,158 sampled
frames passed the lid overlap guard; 22,971 loaded claw observations
included 8,625 with a force different from one third of the foot load.
The route exercised tip contacts; it did not independently demonstrate
an edge- or face-only grip.

### Verification and installation (v37c)

UE 5.9 Win64: 512 arch transitions and six load cases passed, followed
by 34 isolated PIE cases (the two placed starts, six deployment cases,
nine cylinder and six grade/rail cases, three perturbed courses, three
focused crossing/loss cases and five pace/curl runs). The three perturbed
courses changed all 18 spheres; one also varied both rails. All reached
X=13660.11 with at least 0.601 cm sampled lateral rail margin. Removing
the future sphere at (11850,430,1610), 537.68 cm ahead, produced 37
replacement transfers and zero contacts there versus 261 in the reference.
Loss of a loaded sphere held the body, heads and 328 chain points.

The fixed 20 Hz X=3200–13660 comparison against v35j took 466.55 s
versus 471.90 s, with 769 swings and 97,293 loaded claw checks in v37c.
The X=11095–13140 window took 77.65 s versus 79.55 s. All 42 last
airborne samples there already had their touchdown angles. These are
game times, not rendered frame rates.

After installing the native plugin, ordinary Play in `Lvl_ThirdPerson`
from the saved X=8400 matched the 235-swing sequence and the table above
through X=13660.13. `Spread37_main_d1eb9c35dd5841b4b33425bcb45af034`
recorded 13,446 loaded claw checks and 1,264 overlap checks. PIE ended
with no dirty packages. Archive and source hashes:
`Saved/Spread37_f82dd5aef8d44ee0bc880e3f5dd51cb4/summary.json`.

## Automatic starting contacts (v36, UE 5.9)

Move `Beholder_Gait_Demo` to the desired start on level ground before
Play. Only the body needs to move. The four `Beholder_Gait_Goal*`
actors are historical placement aids. `AdvanceGaitDeployment` retains
its `Goals` pin for Blueprint compatibility but does not read the array.
The navigation destination is still a separate actor.

`FPlan::Deploy` reconstructs the original footprint at each folded lower
socket (0/2/4/6): 460 local cm along its X axis plus the closed claw tip
offset. It probes down from socket height at that XY, bounded by the
scaled chain length plus the tip. This tracks translation, yaw and the
measured floor height. The initial stance still requires near-level
ground, three valid claw contacts per foot and a balanced body. The
120-sample extension is preflighted before motion; execution rechecks
the actual body, sockets and supporting collision patches. A missing
floor does not trigger a fallback to the old markers.

Verified v36a on UE 5.9 with the old markers still centred at X=3200.
The isolated X=8400 start reached X=13660.13 after 235 swings. Four
additional starts (original, yaw 37°, raised 25 cm, empty Goals) landed
on 12 claws with matching horizontal footprints in body heading space.
Missing ground refused before extension; removing it at cursor 66 held
the last pose. The placed host alone was saved at (8400,180,1414.997904).
After restart, ordinary Play reached X=8652.28 (23 swings, 915 loaded
claw observations) before the observer stopped PIE. Receipts:
`Saved/Auto36_4d4e101024554ec5a121e33c43a9a08b`.

## Carrying the body across scattered supports (v35, UE 5.9)

`GaitScatter::Search` compares complete routes through the first finish
layer and the next two layers. The score combines an estimate of foot
travel and body transfer time with the stance cost (including reach and
width of the feasible support band). These are search estimates. The
actual schedule depends on joint motion and admissible reactions.

`FPlan::Scattered` computes the entry and exit of a swing separately.
Before lift-off the moving foot must reach the old contact; at touchdown
it must reach the new one. The other three feet must reach both poses.
The body can carry part of a lateral shift through the swing when both
the tripod and the corresponding four-foot stance have room. Drops over
78 cm use a shorter symmetric advance: an earlier asymmetric descent
failed the leg sweep at a rail edge. The full interpolated path still
has to pass the load and collision checks.

`Retiming` varies the clock ramp with body speed. After finding a stable
clock, it tries to recover speed up to the turn limits on scattered
routes above walking pace. Alternating forward and backward passes try
to match the adjacent velocities, then bisect between feasible and
proposed rates. A full pass without changes is required before replacing
the stable clock. Every interior sample must pass `Balance` and the
240 cm/s² limit here. The limit applies to the terrain clock, not to all
other locomotion modes. Lean, curl, opening before touchdown and the
final collision checks run against the selected timings.

### Loss of a future support

`ReplaceCrossing` first rechecks all loaded feet and the target. On a
fully preflighted crossing it can retain up to four more landings before
the missing support. It looks for a slow level four-foot stance, scans
again on the original lateral and longitudinal grid, and plans from
that stance with the previous foot recorded. If the central probes give
no route, short patches get additional probes 8 cm off centre. Search
remains bounded and can refuse a geometrically possible route.

The splice works backwards from a stop, lengthening intervals only
where necessary, checking loads on the approach and on departure from
rest. `CheckedRunway` limits execution to the verified prefix until the
entire new suffix passes preflight. The live sweep still covers each
intervening pose. Already vacated sites stop participating in the future
support check; occupied sites remain live guards. Loss of a loaded
support or a second loss during an incomplete preflight stops the command.

### Planning cost

Phase samples use a common immutable entry pose. Workers build distinct
samples, calculate turn limits and evaluate independent inertial loads.
Unchanged adjacent durations reuse the previous load result within one
retiming call. World queries and pose publication stay on the game thread.
The chain self-test uses the lowest remaining projection to skip separated
links even with a folded tip. A world overlap of the whole limb now checks
four ten-link bounds and a separate eye bound before exact capsule tests.

### Focused verification (v35j)

At fixed 8 Hz from X=8310, `Focus34_placed_ca5d7e6c705549f29359c229e0f9d664`
reached X=13660.11 after 244 swings. The X=11095–13140 window took
81.25 game seconds versus 137.00 for v34k (1.69×). `swing_motion`
counts intervals with the same airborne foot at both ends. On the
scattered crossing the time below 1 cm/s fell from 30.25 to 9.00 s
out of 65.375 and 29.625 s of such intervals, respectively. No sampled
interval here had a stationary body or negative X displacement.

In `redirectB35_placed_141401e205884891b153b58b3c896ee4` the observer
disabled collision on the sphere at (11710,500,1610) during the swing
of slot 2, 405.84 cm ahead of the body. The unchanged run had 105
loaded claw observations on it; the modified run had zero. The planner
detected missing landing index 12 at cursor 1595, retained the prefix
through 2841 and built 37 replacement transfers. The window took 81.75 s.
The run reached the same exit after 245 swings with 23,988 loaded claw
checks. The two runs used 14 spheres each. The observer disabled collision
only in the PIE world; the reference actor and map stayed on disk.

Removing (11860,260,1610) instead exhausted both searches. The body
stopped at X=11304.16 with the three remaining feet loaded. Removing
that sphere one frame after the successful replacement above stopped
the new plan at X=11306.64, still within the verified prefix. Removing
an already loaded sphere during the swing of slot 4 at X=11408.78
invalidated the stance. All three refusals held the body, lower heads
and all 328 chain points at the last observed pose.

`tools/native-staging/scatter_variants.py` varies each of the 18 PIE
spheres independently within ±5/8/3 cm on X/Y/Z and ±5% in uniform
scale. Seeds 19, 41 and 73 each reached X=13660.11 in 244 swings using
14 spheres. The scattered window took 80.875, 80.750 and 80.625 s.
The separate grouped shift moved 13 spheres and used 10 of those.
The combined test `rails4135_placed_6ad9832010a24036ae72f72c03101c01`
also moved both descent rails independently and changed their width
and length. The first search ran out of moves at depth 34. With the
additional off-centre probes it found 11 finishes and selected a
46-transfer crossing. The run reached X=13660.11 with a minimum
observed rail margin of 3.53 cm. This fallback is expensive: the
interval from search exhaustion to comparison was 1.32 s of wall time
in this isolated run.

### Full route at fixed 20 Hz

`Dense34_placed_5bf482b3ae4844d19ac89b370ccb0d73` is the v35j trace
(the observer prefix is shared with v34). Against the v34k 20 Hz run,
X=3200–13660 fell from 528.10 to 471.90 game seconds, and X=11095–13140
from 135.70 to 79.55 s (1.71×). In the latter crossing the torso travelled
891.2 cm during same-foot airborne intervals versus 493.2 cm previously.
Time below 1 cm/s during these intervals fell from 30.10 to 9.75 s.
All 42 swings had the landing angles on the last observed airborne
sample. Each loaded stance had 12 claw contacts, or 9 during a swing.

The full trace contains 769 swings, 9,439 samples and 98,553 loaded
claw observations. The minimum observed rail margin was 3.87 cm, the
hurdle tip gap 5.63 cm and the local coplanar lid gap 2.10 mm. Maximum
landmark error was 0.00284 cm. Maximum socket-to-eye reach on the
scattered section was 237.38 cm (rounded up). Its sampled acceleration
peaked at 239.98 cm/s² (rounded up). The section used 13 spheres and did
not require non-apex contacts. These are sampled measurements, not GPU
frame timings or a guarantee on arbitrary geometry.

At fixed 8 Hz `Crown34_placed_d3f055311c5b47d3a30f9272de36f870`
matched the 20 Hz order of all 769 swings and the final body position.
Against v34k at 8 Hz the same crossing took 79.50 versus 135.75 s
(1.71×); X=3200–13660 took 572.625 versus 629.000 s.

### Frame profiling and installation

The two UE 5.9 builds ran sequentially with `-game -BeholderProfile`
in isolated copies. Rendered window: 1280×720, D3D12, RTX 4060,
active gait at X=3200.01–7000. Each figure is from one run per build.

| Metric | v34k | v35j |
| --- | ---: | ---: |
| Mean FPS | 22.73 | 22.68 |
| Frame time p95 (ms) | 49.21 | 49.45 |
| Longest frame (ms) | 344.53 | 179.78 |
| Mean `surface_ms` | 4.17 | 4.21 |
| Maximum `surface_ms` | 331.65 | 165.39 |

Mean rendered throughput was essentially flat. All 2,602 measured
v35j frames exceeded 16.67 ms. The render profile ends before the
spheres. Separately, fixed 60 Hz `-NullRHI` at X=3200–7300 matched
6,658 active frames and 467 swings. Total measured surface-gait time
fell from 18.363 to 17.948 s (−2.26%). This is CPU-side elapsed time,
not a rendered frame rate.

The validated DLL passed 512 arch transitions, six load cases, 61
isolated scenarios, eight paired lean scenarios, fast at 30 Hz and
`rush` at 45 Hz, plus the focused variants above. In the 80 Hz traffic
suite automatic pace crossed 1.425 s before the obstacle in `window`
and manual pace 3 crossed 1.538 s after it in `manual`. Walking lean
continued after all 24 measured touchdowns.

After a clean restart the main editor loaded the identical DLL.
`Stride35_main_34bbd94762bd42d796a6c9d033d5eb08` matched all 244
focused swings from X=8310 to 13660.11, with 13,899 loaded claw checks.
The crossing took 109.34 game seconds in this variable-rate editor run.
The observer stopped the active command at the test boundary, before
the distant goal. PIE ended with no dirty packages. See
`Saved/Stride35_5bf482b3ae4844d19ac89b370ccb0d73` for the archive.

## Scattered supports and local timing (v34, UE 5.9)

When the two tracks end and no new cross-section fits, `Traverse` can
switch to `Scattered`. The scan runs in the travel frame. It groups
ray hits by component, probes compact high points and long strips, and
looks for a level exit with room to resume the normal stance. Bounds
seed the probes; the planner does not look up actor labels or waypoints
on the obstacle course. Each proposed foot has its own fitted head,
three measured claw patches and a socket-relative reach check.

`GaitScatter::Search` retains up to 192 states per layer, for at most
112 transfers. A state records the four occupied sites, the last foot
and the body pose. `Corridor` intersects the three-foot support region
with the quadrangles before and after landing. It includes the old and
new eye positions in the reach estimate. A long downward transfer can
turn a forward socket toward the landing, crouch, then raise the shell
for an eye passing underneath. Extra forward travel during a swing is
limited by the measured support interval and the neighbouring steps.
On this route `Arch` resamples the curve by arc length, reducing bow
near full extension and turning outwards in a tight fold. The socket,
terminal link, 41 points and individual link limits still apply.

For contoured contacts each of the three calibrated tetrahedra is swept
as a convex shape. The contact is projected onto the moving claw, then
probed on the actual support component. The angle correction uses that
material point's orbital displacement. A separate refinement rotates the
whole head toward the measured contact plane if it reduces the spread of
the three angles. This preserves the three radial planes. The verifier can
reconstruct a non-apex contact from all four bone-local vertices.

`Retiming` limits the local clock by the peak turn of adjacent links.
Backward and forward passes spread braking and acceleration. A failed
load or acceleration check reduces the rate on both sides of that sample;
the planner then recomputes accelerations and checks loads again. The
result still goes through lean preflight and live sweeps. A search hit
alone never authorizes a step.

The scatter scan is bounded to 23.5 m forward and 2.4 m on each side.
It targets stationary supports with a visible upper surface and a level
exit. It can miss small patches, disconnected regions of one component
or a route requiring backtracking. The beam search is not exhaustive.

### Fixed-step comparison

Two isolated `-NullRHI -UseFixedTimeStep -FPS=8` runs on the same
saved course, including the same 18 spheres, gave the following elapsed
game seconds between the first observations at each X coordinate:

| Window (cm) | v33c | v34k | Speed ratio |
| --- | ---: | ---: | ---: |
| 3200–11095 | 808.125 | 476.500 | 1.70 |
| 6850–8100 | 155.500 | 80.750 | 1.93 |
| 8580–9730 | 141.625 | 70.250 | 2.02 |
| 10275–11090 | 153.875 | 64.625 | 2.38 |
| 11095–13140 | stopped | 135.750 | — |
| 3200–13660 | stopped | 629.000 | — |

`Baseline34_placed_f0d88d00cc104a0eba5b4606084d3121` reproduced the
v33c refusal at X=11098.51. `Crown34_placed_8f8498377ba4425ea78e02d94ff060ff`
reached X=13660.11 with the command still active. At the last cylinder
stance the largest within-foot difference between claw angles fell from
13.19° to 0.24°. Across the scattered section this start used 13 sphere
components and 41 transfers; the approach starting at X=8310 used 14 and
42. The 8 Hz timing trace can skip the instant a toe crosses the thin
hurdle, so the denser trace below checks contact coverage. These measurements are
travel times, not rendered FPS.

`Dense34_placed_a874284ad33745039db9776edb2c2d11` at fixed 20 Hz
captured all 12 tips above the hurdle (minimum observed gap 5.63 cm).
The order of all 768 swings and the last body position matched the 8 Hz
run. The independent review checked 109,842 loaded claw observations in
10,563 samples. Minimum observed rail margin was 3.87 cm, the local
coplanar lid gap 2.10 mm and maximum contact error 0.00284 cm. The
scattered section reached 237.37 cm between socket and head. Total
elapsed time at 20 Hz was 528.10 game seconds; publication barriers at
low tick rates affect elapsed time, so use the matched 8 Hz runs for
the speed comparison.

The focused comparison starts at X=8310 in PIE. The normal and shifted
variants reached X=13660.11 in 243 transfers. In the shifted run, 13
spheres moved by (+3, +9 or −6, +2) cm before planning and 10 of the
moved spheres received contacts. In a separate
loss test, disabling a loaded sphere during the swing of foot 4 produced
result −4 at X=11414.46. The body pose, lower heads and 328 chain points
held at the injection sample. The stance was invalidated.

Separate isolated PIE instrumentation called the same convex sweep against
a transient sphere. All 27 combinations (three claws × 26°, 54°, 71° ×
apex, edge midpoint, face centroid) struck the expected component within
0.000008 cm of the intended material point. This tests the rigid feature
query. The 8 Hz course trace did not require a non-apex contact.

### Timing a moving crossing

The v34i `rush` fixture exposed a mismatch between planned link time and
published poses. At X=3492 the body could wait clear of the crossing, but
its front feet were already in the lane at X≈3597. The obstacle caught up
and the command failed. A cycle must publish at least three poses per foot
(curl, spread and touchdown), so the planner now checks a second arrival
estimate using twelve measured frame intervals per cycle. `FTraffic`
tracks this interval once per world observation. Before moving from a
safe stance into one that cannot wait, `TimedCruise` checks the actual
stride length and duration, allowing 80 ms for dispatch. The
nominal check still applies; the slower estimate cannot turn a detected
collision into permission to move. This is a local prediction, not a
guarantee against a sudden reversal or an arbitrary frame stall. Scaling
the entire travel clock a second time double-counted joint limits already
included in the entry speed in v34j. It made the automatic runner miss
the tested gap. The new estimate instead caps the sustained cruise speed.

v34k passed the 15 crossing scenarios at fixed 80 Hz. With the same
obstacle starting 520 cm ahead, the automatic gait accelerated and crossed
1.41 s before the obstacle centre (`window`); manual pace 3 slowed and
crossed 1.55 s after it (`manual`). Minimum sampled claw gaps were 47.11
and 58.60 cm. At fixed 45 Hz the `rush` case slowed and crossed 1.71 s
after the obstacle, with a minimum sampled claw gap of 84.48 cm.

### Installed check (v34k)

The UE 5.9 editor loaded the same DLL as the isolated tests. The archive
`Saved/Crown34_a874284ad33745039db9776edb2c2d11` contains the source
hashes, comparison, drivers, logs and reviews. The build passed 512 arch
transitions, six load checks, 61 isolated scenarios, eight paired lean
runs and the 30 Hz fast run. At walking pace the lean continued after
24 of 24 sampled touchdowns.

`Crown34_main_6beca7193aa54be9a8f757082c7e0b32` moved the start only in
PIE. The main editor matched all 243 swings of the X=8310 reference,
including 42 from paired cylinders through the spheres and rails to the
road. It used 14 spheres and reached X=13660.11. The observer checked
15,483 loaded claw positions, with a maximum error of 0.00242 cm.
X=11095–13140 took 161.33 game seconds in this editor run. The observer
stopped the active command at the test boundary, before the distant goal.
PIE ended with no dirty packages. No level or Blueprint save was needed.

## Shared work in the surface gait (v33c, UE 5.9)

`Live` checks the command, pose and supports before advancing. `SupportsCurrent`
probes the landing list and reuses a result for a goal or planted foot only
when its actual contact patches match. A landing index alone is insufficient:
it can refer to a different grade window. A new dispatch, a redirected route,
a handoff or another commit after a pose publication requires fresh checks.
`CommitChecked` sweeps the intervening transitions, then `Stance` checks the
applied supports and loads. The preflight never substitutes for either.

`FSweepBatch` owns temporary arrays and the last successful claw pose per
foot for a synchronous sweep loop. Only a stationary claw with identical
geometry can skip repeated rays. Movement, normal or penetration changes
require new tests. The shell uses the plan's prebuilt object filter and
ignored actors. Section array descriptors are resolved once per limb pass;
the actor references are still read from the live arrays.

The terrain profile now computes the grade height and pitch together.
`PeakTurn` supplies the adjacent-section angular budget in the planner and
the sweep. The body keeps its load, steering and slope orientation. During
an overlap, `Recover` stages the incoming tilt and `Incline` composes it
with the weighted new swing about the shell centre before compensating the
four chains once. Before accepting the outgoing amplitude, preflight also
checks the fallback with no tilt from the next foot: the residual alone can
exceed the turn budget. The checked prefix stops before the overlap until
the combined pose passes. The stationary four-foot return remains separate.

Coalescing keeps the middle of a swing if the last published pose missed
the curl interval (25–50% of travel). This matters even below 100 ms per
update: a short beat can otherwise jump from a loaded tripod directly to
the pre-landing spread. Unused time stays in the motion credit. At low
frame rates there must be enough updates for curl, spread and touchdown.

`Saved/Opt33_4f27d9552d6e47669d41380cbefb3e72/` contains the results,
comparison, CSVs and drivers. In one standalone NullRHI fixed-60 Hz run per
build, over X=3200–7300, the same 467 swings took 29.745 → 23.949 s of
accumulated `surface_ms` (−19.5%; 9964 → 9968 active updates). Mean
2.985 → 2.403 ms, p95 4.333 → 3.180 ms. This measures work in the gait
timer, not rendered frame rate or travel time.

The isolated build passed 512 arch transitions and six load cases. The
61 PIE cases include the four pace checks at 60 Hz and 15 traffic cases.
The placed course matched all 808 v32e swings to X=13662.48, with 93,879
loaded tip checks and 2.10 mm minimum sampled local clearance. Eight more
100 Hz paired runs checked lean (24/24 walking overshoots, five across
cycles). The fast case at 60 Hz and an extra run at 30 Hz each recorded
curl on 44/44 swings. v33a had rejected the initial residual turn at pose
28; v33b had skipped the curl on slot 4 in a variable-rate run. Only v33c
was installed. The main editor reopened without starting Play.

## Touchdown and recovery (v32e, UE 5.9)

`beholder.SwingLeanDegrees 4` now sets the additional **touchdown**
angle for a full-duration swing. `beholder.SwingLeanSeconds 0.6` sets
that duration. The same smooth duration factor as v31a applies, and
zero degrees disables the effect. `SwingWeight` uses cubic segments
through 0%, 65%, 90% and 100% at 0%, 50%, 80% and 100% of the swing.
`Recover` continues to 105% at one fifth of the recovery interval
(4.2° at the defaults, capped at 5°), then eases back to the base pose.
This is a prescribed angular response about the shell centre.

Recovery lasts up to half the swing duration, capped at 0.30 s and
limited by available transfer time plus half the next swing. The
incoming tilt fades as the next one takes over. At a cycle boundary
`CarryLanding` starts the next plan at the exact accepted touchdown.
If no checked continuation is available, a separately checked return
uses 5–15 stationary transitions on four feet. A safety stop still
holds the accepted pose. The ordinary swing retries at half, quarter
and zero additional lean if required. Overlaps are swept again with
the next swing, and execution rechecks every intervening transition.

Forecast work accounts for these extra sweeps. A late traffic update
can use up to 10 ms of additional preflight at handoff. If stopping
would expose a rear tripod to crossing traffic, the planner can check
a forward exit stride at nominal and delayed start times and require a
safe stopping point. The body is checked against the plan and sockets
against that measured body; this avoids multiplying a tiny rotation
residual by the socket offset. The slope reviewer uses median pitch
with all 12 tips on the corresponding face or pair of rails, since
touchdown now deliberately includes extra pitch and roll.

`Saved/Settle32_4b9d9500b7074b0aa4bad299b22cd671/`: 512 arch
transitions, six load cases, 61 isolated PIE scenarios and eight paired
100 Hz runs passed. The placed copy matched v31a's 808 swings through
X=13662.48, with 93,891 loaded tip checks and a minimum measured local
lid gap of 2.10 mm. In the paired runs 3 of 171 recorded swings needed
reduced amplitude. At walking pace all 24 contacts showed continued
lean after landing, including five cycle boundaries. The final stop
measured 2.168° → 2.277° → 0° with 12 tips loaded. Short peaks may fall
between frames. The installed editor closed during the focused PIE
before the observer exported its data; no main-editor pass claimed.

## Time-dependent swing lean (v31a, UE 5.9, superseded by v32e)

`beholder.SwingLeanDegrees 4` sets the maximum **additional** angle
(0 disables it, capped at 5°). `beholder.SwingLeanSeconds 0.6` sets the
swing time for full amplitude. Values are sampled when preflight starts
a new swing, so already planned steps retain their original settings.
For duration D and elapsed time t, K = clamp(D / fullSeconds, 0, 1).
The extra angle is `degrees * K² * (3 - 2K) * sin²(π t / D)`. D sums
the final planned intervals through touchdown, including mechanical
slowdowns. Editor stalls or waits for traffic do not increase it.

`FPlan::PreflightNext` stages one swing in the existing incremental
preflight, including ahead plans. `Incline` rotates about the shell
centre toward the unloaded socket in the current body frame. It blends
the inverse motion along each lower chain by arc length, retaining the
socket attachment and world head poses. The touchdown pose is the
original plan's. No additional lean is applied during deployment or
opening. If a trial violates a limit or sweep, retry the whole swing at
half, then quarter amplitude, then check the original motion. No time
is added to the planned step. Commit still rechecks all transitions.
The slope reviewer measures terrain alignment with 12 loaded tips.

`Saved/Lean31_6c2a89f3330c4edb9e11b15d45598950/` records 512 arch
transitions, six load cases and 61 passing isolated PIE scenarios.
The placed run matched the previous 808-swing order through X=13662.48.
Eight additional fixed-tick PIE runs paired 0° and 4° in each mode.
`leanComparison.json` and `leanPeaks.txt` record 172 planned swings,
including one half-amplitude retry. Median sampled extra peaks were
1.668°, 0.292°, 0.084° and 0.082° in pace order. These are measurements
on the short straight fixtures, not fixed amplitudes for each mode.

Installed `Lean31_main_cd6076f2c1964905b4025f19e8496128` followed the
same 266 swings from the PIE-only start X=8700 through X=13662.48.
26,949 loaded digit checks; minimum local lid gap 2.10 mm. Matching
2,515 observations to v30g by position, slot and cursor gave a 4.00°
extra peak on the single cylinder, less than 0.00001° difference in
four-foot stance and less than 0.00001 cm head position difference.

## Narrow and curved supports (v30g, UE 5.9)

`FPlan::Traverse` can also start from a level approach when independent
foothold planning fails before committing a route. If the cross-section
has no conventional deck or paired flat tracks, it searches for two
usable lanes on the sampled collision surface. Both front and rear feet
must fit on their respective lanes. The planner uses no actor labels or
cylinder parameters. It looks 70 cm past the detected edge and traces
back to account for staggered ends. It can narrow the stance on the
outgoing deck before the first foot leaves it.

`FitGround` tries successive eye heights. For a curved landing,
`FitClaws` corrects the angle on each spherical orbit against that tip's
local tangent, tracing again after each correction. The three actual
hits define the foot centroid. The swing reserves clearance over the
intervening terrain for the curled claws. A socket-side bias keeps the
arch from flipping as the foot moves under its socket.

`GaitTerrain::SupportBand` intersects the lateral ranges for three
loaded feet and the adjacent four-foot stance at each transfer.
`Distribute` projects along effective gravity, reserves pressure for the
least favourable normal of each tripod and distributes the remainder
over feasible triangles. `Balance` checks net force, moment, minimum
pressure and friction (0.65) including each digit. Full pose preflight
and live contact checks still apply.

This is a bounded search, not arbitrary mesh traversal. The additional
lane search uses centres 32–210 cm apart, centre normal Z ≥ 0.92,
height mismatch ≤ 7 cm and similar longitudinal slopes. It ranks one
pair per cross-section. A viable route may be missed on a tight turn,
rapidly varying profile or if a different candidate was needed.

### Verification

`Saved/Field30_0852b3d7d6aa44818c97a3e11c474ea0/` contains the build
log, source hashes, drivers, `results.json` and `observations.json`.
512 arch transitions, six load cases and 61 isolated PIE scenarios passed.

* The copied level from the normal start reached X=13662.48 with 808
  observed swings without consecutive repeats. The independent reviewer
  checks the finite barrel surfaces, all-12 and mixed support states,
  then the rail and road landings. The placed run used NullRHI at a
  fixed 125 ms game tick.
* The crossing also passed with a 98 cm round beam, a wider ellipse,
  lateral offsets and an 88 cm flat beam. A separate level approach
  crossed a single round beam without a ramp. An 18 cm beam produced
  a refusal on the deck with 12 loaded tips. Removing the single support
  or one of the pair in motion triggered the loss guards.
* Installed `Field30_main_b52b6ee2039d4a8493d76736b955d41b` used the
  PIE-only (8700, 90) start described below. Its 266 swings matched the
  suffix of the copied run through X=13662.48. Across 26,769 loaded tip
  checks the minimum sampled local lid gap was 2.10 mm. Maximum lateral
  tip span changed from 210.49 cm on the deck to 65.86 cm on the single
  cylinder. The largest angle difference within a loaded tripod on
  curved supports was 13.21°. Minimum rail edge margin was 3.70 cm.
* X=10500–11800 took 258 game seconds (about 5 cm/s). X advanced at
  every observation there, with a median tick of 0.333 s in the
  background editor. This does not establish uninterrupted rendered
  motion, target cruise speed or completion of the distant goal.

## Long grades and narrow decks (v29c, UE 5.9)

`FPlan::Traverse` handles a sustained longitudinal slope. It traces a
bounded distance from the current stance, following the measured plane
instead of casting down from a ceiling fixed at the road elevation. At
a break it samples the cross-section ahead for a continuous deck or two
separate tracks. Their centres and widths determine the lateral shift
and stance. A narrow track may need a smaller triangle: the eye moves
up along the contact normal and `FitClaws` solves the same three
spherical orbits again. A centre hit alone never qualifies a foot.

Each planning window ends with four feet on one grade. The next uses
the actual terminal pose, including pitch and the last foot to land.
The longitudinal axis stays horizontal. This lets height accumulate
over successive windows, including on a descent. Each window requires
the normal load, chain, sweep and live contact checks before execution.
An unsupported exit can still leave the creature holding a stance on
the slope. The planner does not promise a route beyond its lookahead.

The extended path is selected when the ascent is still on the same
grade 400 cm beyond the first sample. Cross-sections are sampled every
2 cm out to 440 cm on each side. The ordinary deck candidate needs a
sampled width of at least 186 cm. Paired strips need at least 22 cm
each, 124–216 cm between centres, similar slopes and at most 4 cm of
height difference. These are candidate filters, not guarantees of fit.
The upper limit on the length of an individual search is 26 m. On a
long climb the next search starts early enough to approach an offset
deck. A new window is not a new deployment.

### Verification

`Saved/Rise29_ec80586061b34157b49e017ee7cac1a5/` records the final
build, scripts, hashes, observations and 52 isolated scenarios. Native
checks passed 512 arch transitions and six load cases. The first build
missed a rear approach station; the second reached the deck but the
closing claws would strike the lip. The final path spaces the approach
relative to the seam and reserves the curled tip reach over the lip.

* On the copied level the normal approach reached the old stop at
  X=8906.52, crossed `bp+Pawn12–15` and continued through X=12702.48.
  There were 760 observed swings without a consecutive repeat and
  73,296 loaded tip checks. The new route and grade cases used a fixed
  125 ms game tick in NullRHI. These are not rendered speed tests.
* The mirrored approach and a longer 20° ascent to a deck 1007.28 cm
  above the road passed. The tall test ends on the deck. Removing the
  deck or a rail during traversal held the body, heads, angles and all
  328 points. Without the deck from the start the walker held on the
  slope with 12 contacts.
* Installed `Rise29_main_3ede15c952d34242b84f8704e0565755` used a
  PIE-only start at (8700, 90), translating the host and four deployment
  markers before deployment. It continued to X=12702.48 with 218
  observed swings, 18,450 loaded tip checks and a minimum sampled local
  lid gap of 2.10 mm. Pitch reached +20° and −10°. The tip span on the
  250 cm deck was 210.49 cm; the smallest measured lateral margin on
  either 26.56 cm rail was 3.74 cm. No stationary samples were observed
  across the crest (X=9820–10300). The installed run was focused on
  the new section; the earlier full approach was tested on the copy.
  An earlier observer used an obsolete `bp+Pawn7` transform and exited
  before recording any samples.

## Detour speed verification (v28f, UE 5.9)

See [Going around a wall](#going-around-a-wall-v21-search-v28-steering)
for the steering, footprint and speed rules. The same isolated wall
fixtures were run on both binaries. Times include the approach and exit
over 680 cm of net progress; speeds are medians of straight cycle chords
divided by elapsed game time, not the requested pace.

| Automatic route | v27a time | v28f time | v27a straight | v28f straight |
| --- | ---: | ---: | ---: | ---: |
| Side | 44.46 s | 10.59 s | 30.0 cm/s | 181.3 cm/s |
| Mirror | 44.48 s | 11.28 s | 30.0 cm/s | 184.8 cm/s |

The largest change between consecutive cycle headings dropped from 90°
to 30°. In both directions the stance was already narrower than 220 cm
about 155 cm before the wall. It stayed at 194.49 cm across the wall and
recovered to 244.49 cm. The moving-wall case rerouted and the sealed
passage stopped at the start. The four requested modes gave straight
medians of 30.0, 99.9, 184.0 and 189.5 cm/s on the short side fixture.
The fastest setting did not sustain 350 cm/s.

The isolated placed level took 44.28 → 11.14 s in the X=6120–6720
observation window. Between the exact detour endpoints X=6125.72 and
6725.72 the change was 43.33 → 9.93 s. The final three cycles averaged
89.6, 120.9 and 173.8 cm/s respectively. The installed editor in the
background had a median tick of 333 ms, versus ~18 ms in the isolated
window. Its window time was 131.33 → 120.33 s. The gait retains visible
swing and open-before-load poses even at this low tick rate. The faster
measurement is from NullRHI, not a rendered frame-rate benchmark.

`Saved/Bend28_83c02a5be2394bfba913206202d04712/` records 50 final
isolated cases including the four manual passes and 15 traffic cases.
Native checks passed 512 arch transitions and six load cases. Installed
`Bend28_main_ef47b110761c4188b2125484f45d1c81` matched all 550 swings
through X=8852.27, with no consecutive repeat, 24,261 loaded tip checks,
minimum observed wall clearances of 22.69 cm (tips) and 72.40 cm (shell)
and a minimum local lid gap of 2.10 mm.

## Independent footholds (v27a, UE 5.9)

The ordinary navigation request detects missing ground under either leading
lane before a horizontal ray can see a wall. `FPlan::Footholds` samples a
6 cm grid up to 54 cm either side of each track. Each candidate needs a
three-tip fit and eye clearance. Extra material beyond the toes improves
its score. `GaitFootholds.h` selects a path per socket including the exit,
then interleaves the paths with a bounded search (96 states per layer).
Foot indices in that search are travel-relative; the solver maps back to
the original socket IDs, including the previous landing across commands.

`Synchronize` uses the actual three remaining contacts for each transfer.
It anticipates lift-off with a lateral shift, pitch and roll, and feeds
the planned load shares, reach and phase speed into the arch. Dynamic
reaction, section and collision checks still gate execution. On level
cruise the bend responds to smoothed reactions and reach at the chosen
pace. The four pace fixtures measured median chord distances of
29.59/29.38/28.99/28.87 cm respectively.

The rolling forecast now looks up to four cycles ahead. It budgets the
outstanding sweeps over the available approach time and slows the final
approach to a climb. The whole crossing must pass before starting it.
The time from the first sample of each terrain segment to its first
advancing cursor on the isolated placed level was 15/17/21 ms, compared
with 486/102/5407 ms on v26b. All three advanced on the next observation
in the main editor (~333 ms between samples). Route generation is still
synchronous. These timings measure entry waits, not rendered frame times
or a guarantee of continuous motion under every workload.

### Readiness and limits

| Isolated 350 cm gap fixture | Patches used | Horizontal steps onto patches | Max lateral correction |
| --- | ---: | ---: | ---: |
| Staggered stones | 7/8 | 85.9–103.6 cm | 12 cm |
| Broken, including recessed supports | 8/8 | 78–96 cm | 18 cm |
| 44 cm wide ledges | 7/8 | 99.0–132.1 cm | 24 cm |
| Opposing pitches and rolls | 7/8 | 78.9–102.7 cm | 12 cm |

All four reached the level exit. `tools/review_beholder_surface.py`
checks measured loaded tips against each finite patch, transfer motion,
reaction balance and step order. No stationary intervals were observed
during these swings. Removing a planned stone held the pose; an empty
gap stopped on the near bank. These are temporary PIE fixtures. The
first fixture driver had an early vector-helper and injection setup
error. The original wide broken layout reached the goal but did not
force lateral correction; shifting one patch by 33 cm exercised that
requirement in the final fixture.

This is a local search for broken ground from an aligned level stance
with a level run-out. It scans up to 960 cm from the edge, accepts
surface normals with Z ≥ 0.9, and limits candidate links to 150 cm in
3D and 58 cm of height change. Continuous terraces and connected
inclines retain their station planner. A missing valid path can stop
navigation. The search is bounded and does not guarantee every feasible
crossing will be found.

`Saved/Free27_1f58c6ada7ae4f178e4866433cf0af4e/` contains the isolated
drivers, logs, hashes, `results.json` and `observations.json`. 42 final
isolated cases passed, including 15 traffic cases, along with 512 native
arch transitions and six load cases. Installed
`Free27_main_217d2672ce394db29b5a23cf86c4e320` matched all 562 swings
through X=8852.27, with 25,605 loaded tip observations and a minimum
sampled local lid gap of 2.10 mm. The far goal remains beyond this check.

## Straight-line leg bow (v26b, UE 5.9)

`FPlan::Cycle` requests a 14 cm upward bow for the telescopic straight
cruise profile. `FWave` distributes the quartic rise over the 38 interior
links before contraction, then compensates for their full vector response
to preserve the eye endpoint. The incoming shape blends out over a cycle.
The extra bow is omitted for crouching, narrow stances, waypoint turns,
step clearance and heading changes with a direction dot product ≤0.995.
Applying the same rise after contraction in v26a slowed the fast modes.

The median distance from point 20 to the line through points 1 and 39
on the four flat pace fixtures rose from 21.86–22.31 to 28.79–29.50 cm.
Elapsed game times differed by less than 3% per fixture. These short
tests include starting and braking. Baseline v25d `1c588c0418314be9928d9b36f8943e0e`;
v26b `17052d1452a24f79b30f97a7f0d188e1`, `fd746f3cceb1455e81452336f7c432d7`
and placed `54a45750a7d5467190a6c4b6e397de5f`: 25 isolated PIE passes,
512 arch transitions and six load cases. With permission the four
shortened and repositioned plates (8–11) were saved before staging.
Installed `Bow26_main_6f0eccd9df86421f840420330da6f974` reached X=8852.27
and matched all 558 swings in order. The sampled straight sections measured
28.93 cm in the main editor. Scripts and results:
`Saved/Bow26_54a45750a7d5467190a6c4b6e397de5f/`.

## Connected inclines (v25d, UE 5.9)

At X=6871.27 the earlier demo stopped with navigator result −4. The
approach ramp now leads directly to a ridge and then a valley. The
original scan could not find a level exit within its 720 cm search.
With permission, only the four new external actors `bp+Pawn8` through
`bp+Pawn11` were saved. The planner does not reference those names.

For an ascent, `FPlan::Terrain` looks for opposing transverse normals
ahead. It compares the heights of the two 105 cm lanes over offsets
from −100 to +100 cm, in 5 cm increments. A quintic shift brings the
stance onto the selected line while climbing. Each tripod must fit
independently. The shell follows the upper envelope with smoothed pitch;
swing height instead uses the individual path and two lateral samples.
Shorter steps and earlier lowering near the final lip keep the first
downward reach within the chain limits. The final level stance retains
the lateral offset and ordinary cruise steers toward the destination.

This branch scans up to 40 m of raised terrain (maximum sampled rise
228 cm, up to 64 stations). It still needs a level exit at the end.
It selects one lateral alignment, not a continuously winding path or a
general solution for arbitrary banks. The entire crossing is prepared
and swept before entry. On this layout that is 43 stations, 154 swings
and 32,838 poses. There is a noticeable preflight pause.

### Verification

`Saved/Join25_1a59426a4eb047498b29d9f6540c7563/` contains the build
log, drivers, hashes, `results.json` and `observations.json`. The native
arch check covered 512 transitions and six loads. 38 isolated PIE cases
passed on v25d:

* `97b1adc246d64ce698c8545aaba9a96c`: 34 prior scenarios covering ground,
  traffic, contact loss and inversion.
* `25a06ec10fd74727a1bcbdf6f0998231`: two shorter five-plate routes
  offset to opposite sides, and removal of a future plate on ascent.
  Removal stopped the command with the recorded body, chain points,
  angles and head centres held.
* `1a59426a4eb047498b29d9f6540c7563`: actual placed course on the copy,
  X=10781.06, 626 swings, 293,232 loaded tip checks. The initial hold
  at the ramp was 11.08 game seconds. A separate translated `fulljoin`
  fixture reached the road but the original plates interfered beyond
  its exit; it is excluded from the 38. The fixture setup now disables
  those originals only inside that temporary PIE.

Installed editor `Saved/Join25_main_d00ee2a8753041cca10dd799941d217a.json`:
the observer reached its 1020 s limit at X=10638.29 before the X=10780
marker, so the whole-run assertion did **not** pass. Navigation was still
active. Independent sample review confirmed all four mixed-support
transfers (road, ramp, ridge, valley, road), 12 loaded tips on the road
again, and subsequent ordinary steps. All 614 observed swings match the
copy's prefix with no consecutive repeat. The hold before the ascent was
3.00 game seconds. No sampled stationary intervals during the joined
swings; minimum measured shell gap to the five plates 45.12 cm. Play
ended and no packages were dirty.

## Time-dependent crossings (v24)

`GaitPrediction::FTraffic` keeps per-body observations of movable collision
components blocking Visibility within 32 m. It uses physics velocity or
successive world bounds for kinematic components. It drops stale observations
and treats discontinuous kinematic jumps above 18 m/s as teleports.
Speculative poses share the observations but never advance sensor time.

`FPlan::TimedCruise` compares travel at 0.25, 0.5, 1, 2, 3, 4 and 5 game
seconds. The travel estimate integrates acceleration and braking in at most
50 ms increments. Relative line/box intersection between checkpoints accounts
for both bodies moving, the footprint and an uncertainty margin that grows
with prediction time. The conditional choices are straight, slower, faster
in automatic mode, left, right and yielding on four supports. A manual pace
limits the speed options. A changed velocity invalidates tentative strides.

An alternative must pass approximate reach and balance at the first four
checkpoints, then the real next-cycle solver. Before applying a transition
the live planner checks the imminent path against moving bounds, and still
requires the existing world, poses, claw contacts and command guards.
The obstacle model extrapolates translation, not rotation, acceleration or
another actor's intent. Future poses and arrival times are estimates. A new
obstacle may still force an emergency hold; stopping the gait cannot stop
another actor from entering its occupied space.

The speed/direction choice is for normal level cruise. The solver models
one steering stride and then a return toward the goal. It tests the faster
and turning options again with 20% longer travel time. A slowdown or turn
must also leave a place to stand if the following step is refused. During
yield the same navigator retains its command and checks the four loaded
feet; retry after 0.1 s or a traffic revision. The short-range guard uses
the next 0.5 s of scheduled poses, including the other surface modes.
This does not make a moving component a valid foothold.

Blueprint `TravelForecast(Body)` returns choice, nominal time to conflict
(-1 if none), seconds, world centres and cm/s. Choices 0–5 describe a
cycle-entry estimate (continue, slow, accelerate, left, right, yield).
Choice 6 instead samples the swept part of the actual route from its
current cursor; the arrays can be shorter than seven. Choice -1 means
no data. The two kinds of time origin should not be mixed.

### Installed v24d, 19 December 2026

UE 5.9: 512 arch transitions, six load cases and 35 isolated PIE scenarios
passed. `Saved/Time24_65d83bbf9f74432d84f07bb8450b7b47/` contains the
scripts, test logs, `results.json`, hashes and swing sequences. Receipt
names are `Saved/Time24_<trial>_<suffix>.json`:

* `08c6d21c9fe341909b7b78ec0d708cf6`: `cross`, `opposite`, `early`,
  `late`, `gate`, `reverse`, `quick`, `rush`, `swerve`, `laneleft`,
  `laneright`, `yieldloss`, `yieldtarget`. A moving box crossed in either
  direction. For `cross` and `opposite` the first slower cycle began
  378 cm before the intersection. Early and late traffic kept the requested
  pace; the lane pair steered in opposite directions. `gate` waited on
  12 tips. During a wait, floor loss and target movement stopped the command
  with body and lower head positions held. In v24b a long lateral prediction
  stranded the body on `swerve`; the one-stride return and stopping check
  replaced it. v24c repeatedly issued commands while waiting; v24d retains
  the same serial during a yield.
* `94360c9dc8174be5b60131c535d9d378`: `window` and `manual` used the same
  crossing, 520 cm ahead, transverse speed 310 cm/s. Auto chose acceleration
  and crossed 1.51 s before the obstacle centre. With pace 3 as the ceiling
  it slowed and crossed 2.07 s after. These are sampled centre passage
  differences, not clearance guarantees. Across the 13 completed traffic
  routes, minimum sampled shell/box and toe/box gaps were 93.55 and 20.00 cm.
  The remaining 19 cases are the v23 isolated regressions except `placed`.
  On one 20° `ramp` schedule the largest distance to the closest-in-time
  observed position at the seven checkpoints was 0.162 cm. This measures
  playback of a precomputed route, not accuracy of future traffic estimates.
* `65d83bbf9f74432d84f07bb8450b7b47`: `placed`, 13,415 observations.
  `main_68e62b7c6cb34d4b95ebe2dbc9b8ad6d` in the installed project matched
  the 498 swings in order through X=7652.27, with 68,712 loaded toe checks.
  The moving boxes existed only in isolated PIE. The main demo uses the
  level's existing obstacles. Play ended with no dirty packages.

## Coupled terrain planner (v23)

`FPlan::Terrain` replaces the separate incline and ledge placement lists.
It samples height and pitch in a local travel frame, splitting the profile at
changes in slope or height. A potential landing must fit the actual tripod
in each lane. Centre-line height alone never authorizes a landing.
`GaitTerrain::Search` finds a low-cost path through pairs of fore and hind
stations. It trades extra steps against reach, height changes and loss of
stance width. A narrow strip can be crossed without loading it. A usable
terrace must have support before the next terrace is entered.

`Synchronize` looks at the preceding and following triangles to choose the
start and end of body travel during each swing. It fits the shell height
and pitch to the local profile. Body translation and pitch use shared
Hermite tangents at lift-off and touchdown. Every lower chain is rebuilt
in its moving socket frame, including those whose eyes are fixed in world
space. The solver checks acceleration across contact changes and can
lengthen time to satisfy the friction and moment constraints. The regular
per-pose collision, claw, joint and command checks still apply.

The search is bounded. It starts from a level, spread stance, with the
two foot rows approximately perpendicular to travel. The profile samples
the centre and both 105 cm lanes every 4 cm, considers raised terrain up
to 140 cm above the starting road and requires room for a level exit.
The graph tries three preferred spans; it does not search arbitrary
sideways placements or all possible foot orders. Ordinary cruise,
crouching, detours and piercing-grip transitions retain their own planners.
Pending forecasts can be discarded and rebuilt; loss of a required support
during a committed crossing stops it rather than improvising a landing.

On a slow clock, terrain forecast checks use a soft time budget of 16% of
the frame (2–50 ms). At handoff the checked prefix is retained. Any remaining
sweeps run on the supported stance with 22% of the frame (4–70 ms). The
first lift still requires a complete preflight. Motion credit does not accrue
while waiting. The time budgets do not cap the cost of a single query.

## Incline with a drop at the far end (v22, historical)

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

## Going around a wall (v21 search, v28 steering)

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

The 40 cm cells now describe the free corridor, not the cadence.
`RoundGroundPath` joins collinear cells, trims the adjacent runs at
corners and tries tangent arcs of decreasing radius. Each chord needs
clearance for the compact footprint, and its endpoint needs support.
If a corner cannot be rounded, the speed plan brakes there. On an open
exit the route rejoins the original line early to leave room to accelerate.
`Preview` blends the entry and exit tangents into its reference curve
before solving for body positions and support pressure.

The ground planner also sweeps the 105 cm footprint. It narrows the
stance before the first tight edge, stays compact through the last one,
then opens out on the clear stretch. Each foot can correct its offset by
at most 20 cm in addition to travel. Actual tip probes, chain, collision
and load checks, and the last-landing guard still apply.
If the next edge cannot be prepared, the planner can reject its first
direction and run one new search from the supported stance to the same
exit. A failed live swing does not trigger a mid-air change of route.
Ground detours and approach corrections now use the selected pace
(automatic cruise target 200 cm/s). Each bend adds a speed bound
`sqrt(210 * radius_cm)` to the braking envelope using the remaining
path length and 300 cm/s² deceleration. The terminal bound includes
aligned travel beyond the local exit up to the commanded stopping range.
The next open-road cycle can be previewed before the final touchdown.
If link rotation stretches a telescopic cycle, the planner can compare
it with a conventional arch. The target speed is not guaranteed: turns,
stance changes, joint limits, safe landings and frame time still matter.
This detour gait requires locally level ground. The bounded search can
miss feasible paths.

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

### Installed v23d, 19 December 2026

UE 5.9 isolated build: 512 arch transitions and six load cases passed.
20 PIE scenarios passed (`Saved/Sync23_<trial>_<suffix>.json`):

* `3918739d913a4961adfbd2624072df65`: `placed`, 14,843 samples,
  147,630 loaded toe checks. The three crossings planned 20, 12 and 32
  swings respectively. Measured stationary time as a percentage of each
  complete segment (including preparation), using the same displacement
  threshold of 0.00001 cm and elapsed game time as v22b:

  | Crossing | v22b | v23d | v23d forward travel during sampled swings |
  | --- | ---: | ---: | ---: |
  | Raised block | 81.84% | 0.54% | 156.49 cm |
  | Narrow barrier | 83.76% | 0.00% | 127.37 cm |
  | Incline and drop | 88.42% | 1.87% | 257.91 cm |

  For successive observations of the same free foot, all three crossings
  went from 100% stationary to 0% with no backward X observed. Boundary
  intervals are excluded from this swing-only metric. This is sampled
  motion, not a frame-rate guarantee or a claim of uninterrupted velocity.
* `1460b1b4b00c4c9e8bbb891da2a0d4b8`: `split` (34/41 cm left/right),
  `ramp`, `gentle`, `removed`, `bank`. Removal held the accepted pose;
  an obstructed high-drop landing stopped the approach.
* `e6c7edceb5334276a6358a2e78194877`: `steps` (29→51→21 cm),
  `long` (242 cm), `offset`, `ridge` (64 cm), `newthin`, `moved`, `side`,
  `change`, `sealed`, `gap`, `turn`, `invert`, `loss`, `target`.

v23a encountered the steep exposed end of the inclined plate. The solver
now distinguishes short descending non-supporting faces from landings.
v23b missed the seam in `split`; the three-lane envelope replaces the
single-component requirement. The wall observer switched to the ramp
before the new exit at X=6725.72; the observation window now extends to
X=6800. In the background editor v23c had 24.67 game seconds from ramp
entry to first motion. With v23d this was one observation interval (0.33 s).

Main `Sync23_main_43d37f96779b420792382b94f92c616e.json` matched all
498 observed swings in order, no consecutive repeats, 18,825 loaded
toe checks, 12 contacts restored at X=7500.27 and still moving at
X=7652.27. PIE ended, no dirty packages. Scripts, metrics, logs and hashes:
`Saved/Sync23_3918739d913a4961adfbd2624072df65/`.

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
