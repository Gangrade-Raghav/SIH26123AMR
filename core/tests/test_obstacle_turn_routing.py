"""A newly observed pallet must invalidate unsafe turns in the global lane route."""
import math
from test_dead_chain import _agent


def test_captured_pallet_routes_around_the_unsafe_turn():
    a = _agent("AMR_15")
    a.known_obstacles["pallet"] = (-12.279, -1.924, 1., 1.)
    start = ("X_V06_H3:NE", "N")
    goal = a.g.stations["P04"]
    cost = a._cost_fn()
    base = a.g.route(start, goal.root, goal.heading)
    changed = a.g.route(start, goal.root, goal.heading, cost_fn=cost)
    assert changed is not None and changed != base
    assert math.isinf(a.g.route_cost(base, cost))
    assert math.isfinite(a.g.route_cost(changed, cost))
    # The alternate approach crosses the pallet's lane on a straight segment,
    # where existing L2 bypass can act, rather than turning into its footprint.
    assert ("X_V04_H3:SW", "E") in changed
    assert ("X_V05_H3:SW", "E") in changed


def test_a_cleared_obstacle_does_not_leave_a_stale_turn_ban():
    a = _agent("AMR_15")
    a.known_obstacles["pallet"] = (-12.279, -1.924, 1., 1.)
    start = ("X_V06_H3:NE", "N")
    goal = a.g.stations["P04"]
    base = a.g.route(start, goal.root, goal.heading)
    assert math.isinf(a.g.route_cost(base, a._cost_fn()))
    a.known_obstacles.clear()
    assert math.isfinite(a.g.route_cost(base, a._cost_fn()))
