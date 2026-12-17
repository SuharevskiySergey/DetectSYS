"""Blueprint source for simultaneous eight-limb translation checks.

CheckMovingPeerPair was installed/compiled/saved in BP_BeholderEight;
the all-pairs variant remains uninstalled. Neither function was runtime-tested.

This file has no editor dependency or installation entry point. The emitted
function consumes world-space snapshots; it neither moves actors nor establishes
that the snapshots came from live limbs. It is only a peer-clearance component
of the proposed body-shift transaction, not permission to commit a pose.

Assumptions: eight chains, 41 points each, straight world-space point paths,
constant positive world radii. Rotating-body arcs require another envelope.
The current and candidate snapshots use the same slot/point order.
"""


def moving_peers_dsl():
    """Return source for BP_BeholderEight.CheckMovingPeers.

    Each moving section is enclosed by a capsule about its midpoint-time
    segment, padded by half the larger endpoint displacement. A moving eye is
    enclosed by its midpoint-time sphere plus half its center displacement.
    Comparing these envelopes covers the entire linear transition, including
    contacts between samples. Overlapping envelopes are conservatively refused.

    Zero-length sections are omitted only if collapsed at BOTH endpoints.
    Self-intersection, world obstacles, body collision, support and kinematics
    must be checked separately before applying anything.
    """
    return r'''(fn `CheckMovingPeers`
 (params
  (Before :type "Array of Vector Structure")
  (After :type "Array of Vector Structure")
  (TubeRadii :type "Array of Float (double-precision)")
  (EyeRadii :type "Array of Float (double-precision)"))
 (returns (Clear :type Boolean))
 (if (not (and
  (and (== (`KismetArrayLibrary.Array_Length` Before) 328)
       (== (`KismetArrayLibrary.Array_Length` After) 328))
  (and (== (`KismetArrayLibrary.Array_Length` TubeRadii) 8)
       (== (`KismetArrayLibrary.Array_Length` EyeRadii) 8)))) (return false))
 (for slot (range 8)
  (bind tube (`|GetArrayItem` TubeRadii slot))
  (bind eye (`|GetArrayItem` EyeRadii slot))
  (if (not (and (and (> tube 0.0) (<= tube 1000.0))
               (and (> eye 0.0) (<= eye 1000.0)))) (return false)))
 (for point Before
  (if (not (and
   (and (<= (`KismetMathLibrary.Abs` (.x point)) 100000000.0)
        (<= (`KismetMathLibrary.Abs` (.y point)) 100000000.0))
   (<= (`KismetMathLibrary.Abs` (.z point)) 100000000.0))) (return false)))
 (for point After
  (if (not (and
   (and (<= (`KismetMathLibrary.Abs` (.x point)) 100000000.0)
        (<= (`KismetMathLibrary.Abs` (.y point)) 100000000.0))
   (<= (`KismetMathLibrary.Abs` (.z point)) 100000000.0))) (return false)))
 (for first (range 7)
  (for second (range (+ first 1) 8)
   (for a (range 41)
    (bind ai (+ (* first 41) a))
    (bind aj (+ (* first 41) (`KismetMathLibrary.Min` (+ a 1) 40)))
    (bind a0 (`|GetArrayItem` Before ai))
    (bind a1 (`|GetArrayItem` Before aj))
    (bind a2 (`|GetArrayItem` After ai))
    (bind a3 (`|GetArrayItem` After aj))
    (if (or (== a 40) (not (and
     (`KismetMathLibrary.EqualExactly_VectorVector` a0 a1)
     (`KismetMathLibrary.EqualExactly_VectorVector` a2 a3))))
     (bind am (`KismetMathLibrary.VLerp` a0 a2 0.5))
     (bind an (`KismetMathLibrary.VLerp` a1 a3 0.5))
     (bind ar (+ 0.05 (+
      (select `bool` (== a 40)
       :`true` (`|GetArrayItem` EyeRadii first)
       :`false` (`|GetArrayItem` TubeRadii first))
      (* 0.5 (`KismetMathLibrary.FMax`
       (`KismetMathLibrary.Vector_Distance` a0 a2)
       (`KismetMathLibrary.Vector_Distance` a1 a3))))))
     (for b (range 41)
      (bind bi (+ (* second 41) b))
      (bind bj (+ (* second 41) (`KismetMathLibrary.Min` (+ b 1) 40)))
      (bind b0 (`|GetArrayItem` Before bi))
      (bind b1 (`|GetArrayItem` Before bj))
      (bind b2 (`|GetArrayItem` After bi))
      (bind b3 (`|GetArrayItem` After bj))
      (if (or (== b 40) (not (and
       (`KismetMathLibrary.EqualExactly_VectorVector` b0 b1)
       (`KismetMathLibrary.EqualExactly_VectorVector` b2 b3))))
       (bind bm (`KismetMathLibrary.VLerp` b0 b2 0.5))
       (bind bn (`KismetMathLibrary.VLerp` b1 b3 0.5))
       (bind br (+ 0.05 (+
        (select `bool` (== b 40)
         :`true` (`|GetArrayItem` EyeRadii second)
         :`false` (`|GetArrayItem` TubeRadii second))
        (* 0.5 (`KismetMathLibrary.FMax`
         (`KismetMathLibrary.Vector_Distance` b0 b2)
         (`KismetMathLibrary.Vector_Distance` b1 b3))))))
       (bind (nearA nearB)
        (`KismetMathLibrary.FindNearestPointsOnLineSegments` am an bm bn))
       (if (not (> (`KismetMathLibrary.Vector_Distance` nearA nearB) (+ ar br)))
        (return false))))))))
 (return true))'''


def moving_peer_pair_dsl():
    """One bounded work unit; caller must cover all 28 distinct pairs.

    Slot validation precedes all array access. The caller must keep its snapshots
    unchanged for the entire batch and revalidate them before any pose commit.
    """
    source = moving_peers_dsl()
    source = source.replace('`CheckMovingPeers`', '`CheckMovingPeerPair`', 1)
    source = source.replace(
        '(EyeRadii :type "Array of Float (double-precision)"))',
        '(EyeRadii :type "Array of Float (double-precision)")\n'
        '  (FirstSlot :type Integer) (SecondSlot :type Integer))',
        1,
    )
    source = source.replace(
        '(returns (Clear :type Boolean))',
        '(returns (Clear :type Boolean))\n'
        ' (if (not (and (>= FirstSlot 0)\n'
        '  (and (< FirstSlot SecondSlot) (< SecondSlot 8)))) (return false))',
        1,
    )
    source = source.replace(
        '(for first (range 7)\n  (for second (range (+ first 1) 8)',
        '(bind first FirstSlot)\n (bind second SecondSlot)',
        1,
    )
    source = source.replace('(return false))))))))', '(return false))))))', 1)
    return source
