# Four-leg walking arch (UE 5.9)

`FitWalkingArch` fits a clamped Hermite backbone between the first deployed
section and the penultimate point. A quartic displacement perpendicular to
the chord bows the chain upward. Its amplitude responds to chord compression
and swing phase. The guide is an absolute shape, blended from the actual
route seed, so a second cycle does not add another layer of curvature.
Root seating and the final head vector are fixed. Alternating backward and
forward reach projections shorten overlong links without forcing short
links to full extension. Failure after 12 iterations rejects the candidate.
This is a kinematic controller, not a simulation of elastic forces.

`RouteSlice` selects the arch for the clock-owned lower walking slots.
`WalkingOffset` shares the same swing law with `FootStepOffsetAt`: vertical
rise 0–32, horizontal travel 22–74 and descent 64–96 with quintic easing.
Landing traces use the configured lift minus 2 cm rather than a fixed 4 cm
height gate. The separate stance height-spread limit is still 8 cm.

## Weight transfer and swing

The initial choice and rolling prediction include the change in distance
from the proposed body center to the new foothold. A 6.5% move toward the
centroid of the three remaining supports gives space to unload a foot
earlier, provided the result remains in the walking corridor. The controller
still tests the actual three-contact load before lifting. An unloaded limb
does not count as a contact, even during the first millimetres of lift.

`TryJoinedLift` looks for a stable entry on even body cursors 16–28.
`BuildJoinedLift` superposes the beginning of the swing on the remaining
body poses, checking the changed transitions against section limits,
angular speed, self, peers and world. `JoinTransfer` also checks socket
seating and bends before replacing the suffix. The last pose is copied
directly from the swing cache. `StartCompositeFoot` resumes at that index
instead of lifting twice. With no safe join the original checked sequence
remains available. This is partial overlap: the body can still pause during
the rest of the swing. The four upper sockets do not participate in load
selection. The planner uses kinematic reach and static support; no rigid
body dynamics or friction model is implied.

## Checks

* `tools/native-staging/verify_gait_arch.py`, isolated v11 receipt
  `Saved/GaitArchParity_09063235756b4a659559162ed3706a2f.json`: 512 transitions
  over four repeated synthetic strides, maximum adjacent turn sum 3.711°,
  middle rise 12.935 cm. Includes clearance profiles for ±5 cm landings.
* v10 placed PIE `Saved/ArchRoad_clear_62617fdbe9904975b5a6c036d5ebc9c7.json`:
  nine complete segments, sampled X 3340.96, slot 4 landed 5 cm higher on
  `bp+Pawn4` and continued; upper slots folded. Stopped at a test boundary,
  before descending that obstacle or reaching the distant goal.
* v11 `Saved/JoinedRoad_clear_fabf26dc88dc4bfeb382ce0bc0091094.json`:
  four samples with three positive loads during body motion and simultaneous
  lift, including slots 2, 0 and 4. Earlier run without the centroid reserve
  had no sampled overlap. `Saved/GaitProfile_BB2CCE22411448F1684A74BFDA470AAE.csv`
  stopped at X 3394.19 in composite planning for slot 4. Average 60.08 fps,
  991/4281 frames over 16.67 ms; not stable 60 fps.
  `python tools/review_beholder_arch.py Saved/JoinedRoad_clear_fabf26dc88dc4bfeb382ce0bc0091094.json`
  confirmed four simultaneous motion intervals, maximum sampled support
  drift 4.59e-13 cm and weighted-center XY error 4.55e-13 cm.
  The longer v11 PIE `Saved/JoinedRoad_clear_697308ce66c44fec81eabe10bd78a1af.json`
  reproduced the stop at composite transition 91, after three other feet
  had moved. The navigator had accepted a 16 cm edge near a drop.
* v12 isolated `Saved/GaitArchParity_d62e7c6c9e274049963bb810aad3c711.json`:
  512 transitions, max neighbouring bend 8.251°, section lengths
  10.233–13.020 local cm, seated zero-length prefix retained.

v12 adds an object overlap at the predicted eye center, alongside the
visibility trace. Direct long-distance steps try 100/80/60/40/20 percent
of the allowed length before local search. The full chain preflight and
per-transition checks still decide if movement may proceed. `VerifyGaitSections`
reads the captured component and point arrays directly during automatic
gait. Rollback remains in Blueprint. Frame catch-up is limited to two body
or four swing transitions at normal frame rates.

## Installed results (18 December 2026)

UE 5.9 Win64 `stride59_v12`, driver, body and navigator compiled and
saved. Graph archive `Saved/Arch12_890e14cbf9d549e38636689885b6d402`;
the later 8→12 composite planning batch and readback are in
`Saved/Stride_808d3461461c473a86b3f2ef27209efa`.

* Final PIE `Saved/JoinedRoad_clear_17c7bce53d814fb2b59f36b15fc13eee.json`:
  11 segments completed. The front foot climbed 5 cm, the body took an
  8 cm approach instead of the rejected 16 cm descent, then a 19.999 cm
  step returned the foot to road height. The review script measured 31
  overlapping motion intervals with three loaded feet, maximum sampled
  support drift 4.59e-13 cm and XY load error 4.55e-13 cm. Upper limbs folded.
* Rendered `Saved/GaitProfile_5EDF037C4799497B7268F7842C648E30.csv`, 1280×720:
  180 s cutoff, X 3635.53, still moving, 435.6 cm net at 2.526 cm/s from
  gait activation. First activation at 7.53 s including setup; subsequent
  delay to first body motion 0.470 s (range 0.468–0.497 across 23 commands).
  88 sampled transfers with overlap. Mean 62.05 fps, 2432/10670 active
  frames over 16.67 ms, p95 37.69 ms. Neither stable 60 nor the full road
  was demonstrated.
* Before the final batch-size change, v12 PIE passed slope 4°, rough 1–3 cm,
  6 cm obstacle, stairs up and down, 40 cm wall detour and upper-eye tests
  (`Saved/Flow4_{slope_485170,rough_300e6,obstacle_1c76,stairs_54ec0,wall_3598}*`,
  `Saved/Eyes9_clear_94c277*`). Joined-lift floor loss and target movement
  held the body and all 328 local points at body cursor 24
  (`Saved/JoinLoss_floor_clear_58359c*`, `Saved/JoinLoss_target_clear_e1e48b*`).
