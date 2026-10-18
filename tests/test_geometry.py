import math

from unlabeled_discs.geometry import (ConvexPiece, point_in_polygon, segment_disc_exit, point_seg_dist2,
                                      polyline_point_dist2, polyline_length, polygon_point_dist)
from unlabeled_discs.freespace import Node


def test_point_in_polygon_square():
    sq = [(0, 0), (1, 0), (1, 1), (0, 1)]
    assert point_in_polygon(0.5, 0.5, sq)
    assert not point_in_polygon(1.5, 0.5, sq)
    assert not point_in_polygon(0.5, -0.1, sq)


def test_point_seg_dist2():
    assert point_seg_dist2(0, 1, -1, 0, 1, 0) == 1.0
    assert point_seg_dist2(3, 0, -1, 0, 1, 0) == 4.0
    assert polyline_point_dist2([(0, 0), (1, 0), (1, 1)], 2, 1) == 1.0
    assert polyline_point_dist2([(0.5, 0.5)], 0.5, 1.5) == 1.0
    assert abs(polyline_length([(0, 0), (3, 4), (3, 5)]) - 6.0) < 1e-15
    assert abs(polygon_point_dist(0.5, 2.0, [(0, 0), (1, 0), (1, 1), (0, 1)]) - 1.0) < 1e-15


def test_segment_disc_exit():
    # segment along the x-axis through a unit disc centred at (5, 0)
    t, clipped = segment_disc_exit(0, 0, 10, 0, 5, 0, 1.0)
    assert abs(t - 0.6) < 1e-12 and not clipped
    assert segment_disc_exit(0, 0, 10, 0, 5, 1, 1.0) is None       # exactly tangent: open disc missed
    assert segment_disc_exit(0, 0, 10, 0, 5, 1 - 1e-9, 1.0) is not None
    assert segment_disc_exit(0, 0, 10, 0, 5, 3, 1.0) is None
    t, clipped = segment_disc_exit(0, 0, 5.5, 0, 5, 0, 1.0)
    assert t == 1.0 and clipped
    assert segment_disc_exit(7, 0, 10, 0, 5, 0, 1.0) is None       # disc entirely before the segment
    t, _ = segment_disc_exit(0, 0, 10, 0, 5, -1.9, 2.0)              # the Fig. 3 numbers
    assert abs(10 * t - (5 + math.sqrt(4 - 1.9 ** 2))) < 1e-12


def test_convex_piece_touching_is_free():
    sq = ConvexPiece([(0, 0), (1, 0), (1, 1), (0, 1)])
    eps = 1e-9
    assert sq.contains_strict(0.5, 0.5, eps)
    assert not sq.contains_strict(1.0, 0.5, eps)
    assert not sq.contains_strict(1.0 - 1e-10, 0.5, eps)
    assert sq.segment_enters(-1, 0.5, 2, 0.5, eps)
    assert not sq.segment_enters(-1, 1.0, 2, 1.0, eps)        # along the boundary
    assert not sq.segment_enters(-1, 1.0 + 1e-10, 2, 1.0 + 1e-10, eps)
    assert not sq.segment_enters(-1, 2, 2, 2, eps)
    assert sq.segment_enters(0, 0, 1, 1, eps)                 # diagonal through the interior enters
    assert not sq.segment_enters(-1, -1, 0, 0, eps)           # ends at a corner


def test_tangent_test_supporting_line():
    # wedge with incoming tangent along +x and a 30 degree left turn
    th = math.radians(30)
    n = Node(0, 0, (1, 0), (math.cos(th), math.sin(th)))
    ok = lambda deg: n.tangent_ok(math.cos(math.radians(deg)), math.sin(math.radians(deg)))
    assert ok(0) and ok(180) and ok(30) and ok(210)      # along the tangents
    assert ok(20) and ok(200) and ok(10) and ok(190) and not ok(-10) and not ok(170)
    assert not ok(90) and not ok(270) and not ok(45) and not ok(240) and not ok(100)
    free = Node(0, 0)
    assert free.tangent_ok(0.3, -0.9)


def test_deterministic_trig_matches_libm():
    import random
    from unlabeled_discs.dtrig import dsin, dcos, datan2, dacos
    rng = random.Random(0)
    for _ in range(2000):
        x = rng.uniform(-8, 8)
        assert abs(dsin(x) - math.sin(x)) < 4e-16
        assert abs(dcos(x) - math.cos(x)) < 4e-16
        y = rng.uniform(-3, 3)
        assert abs(datan2(y, x) - math.atan2(y, x)) < 8e-16
        c = rng.uniform(-1, 1)
        assert abs(dacos(c) - math.acos(c)) < 8e-16
    assert datan2(0.0, 0.0) == 0.0 and datan2(1.0, 0.0) == math.pi / 2 and datan2(-1.0, 0.0) == -math.pi / 2
    assert dacos(1.0) == 0.0 and dacos(-1.0) == math.pi and abs(dacos(0.0) - math.pi / 2) < 1e-16
    assert abs(datan2(1.0, -1.0) - 3 * math.pi / 4) < 1e-15 and abs(datan2(-1.0, -1.0) + 3 * math.pi / 4) < 1e-15
