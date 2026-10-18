# Facts extracted from the paper (used as test fixtures)

Source: K. Solovey, J. Yu, O. Zamir, D. Halperin, *Motion Planning for Unlabeled Discs
with Optimality Guarantees*, Robotics: Science and Systems (RSS), 2015.

## Assumptions (Sec. III-A, Fig. 1), in units of the robot radius r
- (1) every pair of start/goal positions is separated by at least 4r;
- (2) every start/goal position is at distance at least sqrt(5) r ~ 2.236 r from the obstacles.
- Sec. VII-A conjectures (2) can be lowered to sqrt(13 - 6 sqrt 3) r ~ 1.614 r (unproven).

## Algorithm (Sec. III-B, V-A)
Repeat m times: shortest path for every (start, goal) pair in the current free space;
optimal assignment (Hungarian) -> path set Gamma; pick a *standalone* goal t_k (no other
path of Gamma passes within 2r of t_k; Theorem 4 says one exists); if gamma_k is not
within 2r of any other start it is a 0-hop path, else take the farthest point x on gamma_k
that is within 2r of some start s_i and emit the 1-hop path s_i -> x -> (rest of gamma_k).
Remove the start that moved and t_k; add the disc B_r(t_k) to the obstacles (so the free
space loses B_2r(t_k)).

## Guarantees
- Completeness (Theorem 11) when each connected component of the free space holds the same
  number of starts and goals.
- Cost (Theorem 12): |Pi| <= OPT + 4 r m. Each 1-hop iteration adds at most 4r
  (Corollary 10: |H| + |switch path| = |gamma_i| + |gamma_k| + 4r).
- Running time O~(m^4 + m^2 n^2) (Theorem 13).

## Fig. 3 worked example (ours, consistent with the figure)
r = 1, no obstacles. s_k=(0,0), t_k=(10,0), s_i=(5,-1.9), t_i=(10.5,-4).
Gamma = {s_k->t_k (10), s_i->t_i (5.8873)}; both goals standalone; t_k chosen first (lowest
index) -> gamma_k is blocked by s_i; x = (5 + sqrt(4 - 1.9^2), 0) = (5.6245, 0);
|H| = 2 + (10 - 5.6245) = 6.3755; switch path length 5.6245 + 2 + 5.8873 = 13.5118;
|H| + |switch| = |gamma_i| + |gamma_k| + 4 = 19.8873.

## Table I (every scenario bounded by [-1,1]^2)
| | Grid | Triangles | Maze | Cross |
|---|---|---|---|---|
| robots m | 40 | 32 | 26 | 8 |
| workspace vertices n | 4 | 118 | 56 | 44 |
| robot radius | 0.05 | 0.034 | 0.035 | 0.09 |
| lower bound |Gamma_1| | 36.33 | 10.41 | 154.86 | 12.11 |
| actual cost |Pi| | 37.16 | 10.69 | 155.21 | 12.4 |
| 0-hop paths | 25 | 32 | 14 | 7 |
| 1-hop paths | 1 | 0 | 12 | 1 |
| total time (s), 2015 C++/CGAL | 311 | 6394 | 800 | 19 |

Inconsistency: the grid column reports 25 + 1 = 26 iterations for a 40-robot instance (every
other column sums to m). See PAPER_ERRATA.md.

## Fig. 4 scenario reconstructions
Only the grid can be reconstructed exactly from the figure: a 9x9 lattice with spacing 0.2
(= 4r) from -0.8 to 0.8, the centre cell empty; rows 1-4 and the left half of row 5 are
starts (40), the right half of row 5 and rows 6-9 are goals (40). An independent optimal
assignment with straight-line costs (scipy linear_sum_assignment) gives 36.3395, matching
the reported lower bound 36.33.
Maze and cross are reconstructed from the figure geometry (coordinates read off the image,
rounded); triangles is regenerated randomly with the same counts (32 robots, 38 triangles,
r = 0.034). Their Table I numbers are therefore only approximate references.
