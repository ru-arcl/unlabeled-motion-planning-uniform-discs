# Where the paper (or its table) is inaccurate

Each item has a reproduction. Nothing here changes the main results.

## E1. Table I, grid column: iteration counts do not add up
Table I reports 25 zero-hop and 1 one-hop paths for the grid scenario, i.e. 26 iterations,
but the grid instance has m = 40 robots and the algorithm runs exactly m iterations (each
iteration retires one start and one goal). Every other column sums to m (32, 26, 8).
Reproduction: `python -m unlabeled_discs.cli run grid` prints 40 moves.
(Our run on the exact grid reconstruction: see docs/notes/RESULTS.md.)

## E2. Proof of Lemma 9 relies on an unstated fact
The proof says the switch path can interfere with t_k "only along x s_i, due to the
definition of x". The definition of x only concerns start positions, so by itself it says
nothing about the prefix of gamma_k before x. The claim still holds: once a shortest path
enters B_2r(t_k) it goes straight to t_k (Lemma 1 makes the straight segment free and
strictly shorter than any detour), so the prefix of gamma_k before x, which ends outside
B_2r(t_k) because |x - s_i| <= 2r and |s_i - t_k| >= 4r, never entered B_2r(t_k).

## E3. Definition 6 and the tangency at x
Definition 6 takes the *farthest* point x of gamma_k that is within 2r of some start.
With open discs the set of such points is relatively open, so at x itself
B_r(x) and B_r(s_i) are tangent, not intersecting; Theorem 7's proof speaks of "a single
start position s_i for which B_1(x) ∩ B_1(s_i) ≠ ∅". Read "the closure"; the construction is
unaffected. Also, Definition 6 does not exclude i = k, but including s_k changes nothing:
a shortest path never re-enters B_2r(s_k) after leaving it (same argument as E2).

## E4. Workspace vertex counts for maze and cross cannot be matched from the figures
Fig. 4c shows 4 full bars and 3 split bars (10 rectangles) inside a square:
4 + 10*4 = 44 vertices, while Table I says 56. Fig. 4d shows two diagonal bars and four
wall stubs: 4 + 6*4 = 28, while Table I says 44. The figures may be simplified renderings
of the actual inputs (which are lost). Our reconstructions use the figure geometry.
