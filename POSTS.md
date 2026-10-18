# Social posts (to go with docs/figures/demo.gif)

## LinkedIn

Back in 2015 we asked a simple question: if a fleet of identical disc robots has to reach a set of goal positions, and nobody cares which robot ends where, how close to the optimal total distance can a complete algorithm get?

Our RSS 2015 paper (with Kiril Solovey, Or Zamir and Dan Halperin) answered it: total length at most OPT + 4rm, found or refuted in polynomial time, no sampling, no parameters. The trick is an optimal assignment that ignores robot-robot collisions and always contains a "standalone" goal; the robot headed there either walks freely or hands the goal to the waiting robot that sits farthest along its path. Each hand-off costs at most four radii, and because every path stays clear of the robots that are not moving, the whole fleet moves at once.

The original C++/CGAL code is gone, so we rebuilt the project from the paper: a dependency-free Python package, a bit-identical JavaScript engine, independent oracles on random inputs, and a browser demo where you can drag discs and watch the plan change, with all robots moving at once. The four scenarios from the paper that took between 19 seconds and almost two hours with exact arithmetic in 2015 now plan in a second or two of pure Python.

Demo: https://ru-arcl.github.io/unlabeled-motion-planning-uniform-discs/
Code: https://github.com/ru-arcl/unlabeled-motion-planning-uniform-discs

#robotics #motionplanning #multirobot #algorithms #opensource

## X / Twitter (thread)

1/ Unlabeled disc robots, polygonal obstacles, minimise total distance. Complete algorithm, cost ≤ OPT + 4rm. We published this at RSS 2015; the code was lost, so we rebuilt it from the paper. Drag a disc and watch it replan: https://ru-arcl.github.io/unlabeled-motion-planning-uniform-discs/

2/ The idea: solve the assignment problem as if robots could pass through each other. That gives a lower bound and, always, a "standalone" goal that no other planned path comes near. Send a robot there and treat it as an obstacle. Repeat m times.

3/ If the chosen path passes a waiting robot, that robot hops onto the path and takes the goal instead. The robot that lost its goal gets a new one next round. Every hop costs at most 4 radii, hence OPT + 4rm.

4/ The refresh: pure-Python core (no deps), a JS port that reproduces the Python doubles bit for bit, independent brute-force/LP/visibility oracles on random instances, and a validator that checks every move for collisions. The paper's scenarios plan in a second or two instead of seconds to hours.

5/ Code (BSD-3): https://github.com/ru-arcl/unlabeled-motion-planning-uniform-discs
Paper: Solovey, Yu, Zamir, Halperin, "Motion Planning for Unlabeled Discs with Optimality Guarantees", RSS 2015.
