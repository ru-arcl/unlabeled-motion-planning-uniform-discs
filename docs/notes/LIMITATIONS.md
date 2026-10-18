# Known limitations

## L1. A zero-slack gap can only be crossed along its tangent

Obstacle pieces are exact: edge bands, disc sectors of radius r at convex vertices and discs of
radius 2r around parked robots (`ArcPiece`). Any passage with positive slack is therefore open,
however small the slack. The graph nodes, however, sit on the circumscribed polygons of the
arcs (a little outside the grown region), so a passage of *exactly* zero slack, two grown
obstacles touching at a single point, offers no node at the contact point. A path can still
cross it along the common tangent (a straight segment through the contact point is accepted),
but a path that would have to bend there, as the exact shortest path does when start and goal
are not aligned with the tangent, is not found: the planner reports "no solution" although
the paper's open-disc model admits one. Reproduction: `tests/test_limitations.py`,
`test_zero_slack_gap_is_crossed_only_along_the_tangent` (two squares whose corners are exactly
2r apart). Exactly-touching inputs are a measure-zero set; exact circular-arc visibility graphs
(the original CGAL implementation) would remove the limitation.

## L2. Arc-length approximation

Paths bend at circumscribed-polygon vertices instead of following the arc, so lengths exceed
the exact-arc optimum by at most the factor 1 / cos(arc_step / 2) on the curved parts (0.4% at
the default 10 degrees). The reported lower bound |Gamma_1| is the optimum over this node set,
so it can exceed the true |Gamma_1| by the same factor on the curved parts; the OPT + 4rm
guarantee is proved relative to the polygonal optimum.

## L3. Exact tangency between a path and a waiting robot

"Within 2r" is implemented as distance < 2r - eps with eps = 1e-9 x scene size, consistently
for the standalone test and the 0-hop test. A path at distance between 2r - eps and 2r counts
as not interfering (the paper's open discs agree at exactly 2r); rotating such an input by a
few degrees can move the distance across eps and change a 0-hop move into a 1-hop move. Both
results are valid and within the bound. Paths may likewise approach obstacles and parked
robots to within eps of the exact clearance; the validator allows 1e-7.
