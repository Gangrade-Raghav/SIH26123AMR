"""Deadlock Resolution Protocol: classification, plans and the chain reverse (nrda_fleet/deadlock.py)."""

from __future__ import annotations

import math

from nrda_fleet.deadlock import (DRPPlan, Member, ProgressWatch, classify, deadlock_group, make_plan,
                                 plan_backoffs, corridor)

L, W = 1.2, 0.78
NO_STATIC = lambda x, y, th: False  # noqa: E731


def m(rid, x, y, th=0.0, prio=2, lane="H2/A", core=False, station=False, bypass=False, path=()):
    return Member(rid, x, y, th, 0.0, prio, lane, core, station, bypass, (), path)


def test_classify_every_type():
    assert classify([m("AMR_1", 0, 0), m("AMR_2", -1.8, 0)], False)[0] == "D1"
    assert classify([m("AMR_1", 0, 0), m("AMR_2", 3, 0, th=math.pi)], False)[0] == "D2"
    assert classify([m("AMR_1", 0, 0, bypass=True), m("AMR_2", 3, 0.6, lane="H2/B")], False)[0] == "D2"
    assert classify([m("AMR_1", 0, 0, core=True), m("AMR_2", 0, 2, th=-math.pi / 2, lane="V01/B")], False)[0] == "D3"
    assert classify([m("AMR_1", 0, 0, station=True), m("AMR_2", 2, 0)], False)[0] == "D4"
    assert classify([m("AMR_1", 0, 0), m("AMR_2", 0, 2, lane="V01/B")], True)[0] == "D5"
    assert classify([m("AMR_1", 0, 0), m("AMR_2", 0, 2, lane="V01/B")], False)[0] == "D6"


def test_queue_leader_goes_first_followers_hold():
    grp = [m("AMR_3", 0.0, 0.0), m("AMR_7", 1.8, 0.0)]  # AMR_7 is ahead (heading +x)
    plan = make_plan(grp, {x.rid: x for x in grp}, "AMR_3", 1, 10.0, False, NO_STATIC, L, W)
    assert plan.kind == "D1" and plan.priority == "AMR_7"
    assert [(mv.rid, mv.action) for mv in plan.moves] == [("AMR_3", "hold"), ("AMR_7", "pass")]


def test_crossing_occupant_has_priority_and_others_back_off():
    inside = m("AMR_5", 0.0, 0.0, core=True, path=((3.0, 0.0),))
    waiting = m("AMR_2", 1.6, 0.0, th=math.pi, lane="H2/B")  # facing it, in its way
    grp = [inside, waiting]
    plan = make_plan(grp, {x.rid: x for x in grp}, "AMR_2", 1, 0.0, False, NO_STATIC, L, W)
    assert plan.kind == "D3" and plan.priority == "AMR_5"
    mv = plan.move_of("AMR_2")
    assert mv.action == "backoff" and mv.dist > 0
    # after the back-off AMR_2 is clear of the priority robot's corridor
    from nrda_fleet.deadlock import _body, _hits
    after = _body(waiting.x - mv.dist * math.cos(waiting.th), waiting.y, waiting.th, L, W)
    assert not _hits(after, corridor(inside, L, W))


def test_chain_reverse_pushes_the_robot_behind_first():
    prio = m("AMR_1", 0.0, 0.0, path=((3.0, 0.0),))
    yielder = m("AMR_4", 1.8, 0.0, th=math.pi, lane="H2/B")  # facing AMR_1
    behind = m("AMR_9", 3.3, 0.0, th=math.pi, lane="H2/B")  # right behind the yielder
    everyone = {x.rid: x for x in (prio, yielder, behind)}
    moves, swept, why = plan_backoffs([yielder], corridor(prio, L, W), everyone, NO_STATIC, L, W, {"AMR_1"})
    assert why == ""
    assert [mv.rid for mv in moves] == ["AMR_9", "AMR_4"]  # deepest in the chain moves first
    assert all(mv.dist > 0 for mv in moves) and swept


def test_infeasible_chain_falls_back_to_reroute():
    prio = m("AMR_1", 0.0, 0.0, path=((3.0, 0.0),))
    yielder = m("AMR_4", 1.8, 0.0, th=math.pi, lane="H2/B")
    wall_behind = lambda x, y, th: x > 2.0 or x < -0.1  # noqa: E731 (neither robot can reverse)
    grp = [prio, yielder]
    plan = make_plan(grp, {x.rid: x for x in grp}, "AMR_1", 1, 0.0, False, wall_behind, L, W)
    assert plan.move_of("AMR_4").action == "reroute" or plan.move_of("AMR_1").action == "reroute"


def test_obstacle_deadlock_reroutes_the_robot_facing_it():
    grp = [m("AMR_2", 0.0, 0.0), m("AMR_6", 0.0, 2.0, lane="V09/A")]
    plan = make_plan(grp, {x.rid: x for x in grp}, "AMR_2", 1, 0.0, True, NO_STATIC, L, W, facing_obstacle="AMR_6")
    assert plan.kind == "D5" and plan.move_of("AMR_6").action == "reroute" and plan.priority == "AMR_2"


def test_escalation_rung_three_reroutes_lowest_precedence():
    grp = [m("AMR_2", 0.0, 0.0, prio=3), m("AMR_6", 0.0, 2.0, lane="V09/A", prio=1)]
    plan = make_plan(grp, {x.rid: x for x in grp}, "AMR_2", 3, 0.0, False, NO_STATIC, L, W)
    assert plan.move_of("AMR_6").action == "reroute"


def test_plan_round_trips_through_the_peer_bus():
    grp = [m("AMR_3", 0.0, 0.0), m("AMR_7", 1.8, 0.0)]
    plan = make_plan(grp, {x.rid: x for x in grp}, "AMR_3", 1, 12.3, False, NO_STATIC, L, W)
    back = DRPPlan.from_json(plan.to_json())
    assert back.epoch == plan.epoch and back.moves == plan.moves and back.zone == plan.zone


def test_group_merges_cycle_and_nearby_stalled_robots():
    members = {r: m(r, x, 0.0) for r, x in (("AMR_1", 0.0), ("AMR_2", 1.8), ("AMR_3", 3.6), ("AMR_4", 20.0))}
    groups = deadlock_group([["AMR_1", "AMR_2"]], ["AMR_3", "AMR_4"], members)
    g = next(g for g in groups if "AMR_1" in g)
    assert g == {"AMR_1", "AMR_2", "AMR_3"}  # AMR_4 is 20 m away: its own group


def test_no_progress_watchdog():
    w = ProgressWatch()
    assert not w.update(0.0, 0.0, 0.0, True)
    assert not w.update(10.0, 0.1, 0.0, True)
    assert w.update(20.5, 0.1, 0.0, True)  # < 0.3 m in 20 s while driving
    assert not w.update(21.0, 1.0, 0.0, True)  # moved: reset
    assert not w.update(60.0, 1.0, 0.0, False)  # not driving (loading, parked): never stalled


# ------------------------------------------------------------------ agent integration (the protocol path)

import pytest  # noqa: E402

from nrda_fleet.agent import AgentConfig  # noqa: E402
from nrda_fleet.lane_graph import LaneGraph  # noqa: E402
from nrda_fleet.sim2d import Sim2D  # noqa: E402
from nrda_fleet.site import Site  # noqa: E402
from nrda_fleet.tasks import Task  # noqa: E402


@pytest.fixture(scope="module")
def world():
    s = Site.load()
    return s, LaneGraph.load_or_build(s)


def test_agents_coordinate_a_wait_for_cycle(world):
    site, graph = world
    sim = Sim2D(site, graph, AgentConfig(), robots=2, seed=1, lidar=False)
    sim.add_tasks([Task("T1", "P09", "drop_1", 2, 1.0, 900), Task("T2", "P03", "drop_2", 2, 1.0, 900)])
    sim.run(20.0)
    a1, a2 = sim.robots["AMR_1"].agent, sim.robots["AMR_2"].agent
    # force a persistent 2-cycle as both replicas would gossip it
    a1.waiting_for = ["AMR_2"]
    a1.peers["AMR_2"].waiting_for = ["AMR_1"]
    for cyc in (("AMR_1", "AMR_2"), ("AMR_2", "AMR_1")):
        a1._cycle_since[cyc] = sim.t - 10.0
    a1._drp_tick(sim.t)
    assert a1._drp_mine is not None  # AMR_1 (lowest number) coordinates
    plan = a1._drp_mine
    assert set(plan.members) >= {"AMR_1", "AMR_2"} and plan.priority in plan.members
    # the plan reached AMR_2 over the bus and it adopted its part
    sim.run(0.5)
    assert plan.epoch in a2._drp_plans


def test_parking_bay_contention_reassignment(world):
    site, graph = world
    from nrda_fleet.agent import EdgeAgent
    from nrda_fleet.allocation import StationDistances
    from nrda_fleet.deadlock import Move
    from types import SimpleNamespace

    dist = StationDistances(graph)
    ag = EdgeAgent("AMR_20", graph, dist, lambda m: None, AgentConfig(), "REST_E1")
    ag.pose = (26.79, 4.95, 0.0)
    ag.station = None
    ag.goal = "REST_E1"
    ag.mode = "to_park"
    ag.t = 100.0

    # Peer AMR_19 is parked at REST_E1
    p19 = SimpleNamespace(
        robot_id="AMR_19", stamp=100.0, x=26.83, y=4.90, th=0.0, v=0.0, w=0.0,
        battery=1.0, mode="parked", station="REST_E1", goal="", legs=(), claims=(),
        waiting_for=(), bypass=False, health="HEALTHY",
    )
    ag.peers["AMR_19"] = p19
    ag.peer_heard["AMR_19"] = 100.0
    ag.waiting_for = ["AMR_19"]

    # Trigger mode handling
    ag._l5(ag.t)

    # Robot must have reallocated away from REST_E1 to a free parking bay
    assert ag.goal != "REST_E1"
    assert ag.goal.startswith("REST_")
    assert ag.mode == "to_park"
    assert len(ag.legs) > 0


def test_intersection_blocked_turn_reroute(world):
    site, graph = world
    from nrda_fleet.agent import EdgeAgent
    from nrda_fleet.allocation import StationDistances
    from nrda_fleet.deadlock import Move

    dist = StationDistances(graph)
    ag = EdgeAgent("AMR_17", graph, dist, lambda m: None, AgentConfig(), "REST_E1")
    ag.pose = (-11.3, 0.29, -1.57)
    ag.station = None
    ag.v = 0.0
    # Box 1 blocks H3/A near intersection X_V05_H3
    ag.known_obstacles["lidar:AMR_11:3"] = (-12.45, -2.0, 1.0, 1.0)
    ag._sync_static_blocks()
    ag._go("P01", "to_pickup")

    # Initial plan turns at X_V05_H3:NW without a phantom forward-pad wait on opposite-lane cell H3/A[35]
    plan1 = ag.sched.plan(0.0, *ag.pose, ag.v, ag.legs)
    assert ("H3/A", 35) not in [w.res for w in plan1.waits]

    # Handle wait and forbid resource
    ag._forbid_resource("H3/A", 35)
    ag._reroute("avoiding blocked intersection cell")

    # After reroute, the robot detours and plan executes without wait on cell 35
    plan2 = ag.sched.plan(0.0, *ag.pose, ag.v, ag.legs)
    assert ("H3/A", 35) not in [w.res for w in plan2.waits]


def test_skip_passed_legs_preserves_drp_backoff(world):
    """_skip_passed_legs() must never pop a reverse=True or drp_backoff leg."""
    site, graph = world
    from nrda_fleet.agent import EdgeAgent
    from nrda_fleet.allocation import StationDistances
    from nrda_fleet.deadlock import Move
    from nrda_fleet.trajectory import Leg

    ag = EdgeAgent("AMR_8", graph, StationDistances(graph), lambda m: None, AgentConfig(), "REST_E1")
    ag.pose = (24.608, -8.900, -0.420)
    ag.station = None
    ag.legs = [Leg("move", 24.06, -8.65, reverse=True, v_max=0.3, tag="drp_backoff")]
    ag._skip_passed_legs()
    assert len(ag.legs) == 1
    assert ag.legs[0].tag == "drp_backoff"


def test_drp_backoff_clears_active_bypass(world):
    """Issuing a DRP backoff must cancel any active L2 bypass so it cannot delete the backoff leg."""
    site, graph = world
    from nrda_fleet.agent import EdgeAgent
    from nrda_fleet.allocation import StationDistances
    from nrda_fleet.deadlock import Move

    ag = EdgeAgent("AMR_8", graph, StationDistances(graph), lambda m: None, AgentConfig(), "REST_E1")
    ag.pose = (24.608, -8.900, -0.420)
    ag.mode = "to_drop"
    ag.t = 10.0
    ag.bypass = object()
    ag.book.extra[("H2/A", 109)] = []
    plan = DRPPlan("AMR_4:100", "AMR_4", "D3", "AMR_4",
                   [Move("AMR_8", "backoff", 0.6, 0), Move("AMR_4", "pass", 0.0, 1)],
                   [], ["AMR_4", "AMR_8"], 1, 10.0, 30.0)
    ag._drp_on_plan(plan)
    assert ag.bypass is None
    assert not ag.book.extra
    assert ag.legs and ag.legs[0].tag == "drp_backoff"


def test_in_place_rotation_uses_physical_margin(world):
    """Rotating in place at (20.2, -10.06) must not claim phantom adjacent-lane cell V14/A[29]."""
    site, graph = world
    from nrda_fleet.claims import ClaimBook
    from nrda_fleet.scheduler import Scheduler
    from nrda_fleet.trajectory import Leg

    book = ClaimBook("AMR_8")
    sched = Scheduler(graph, book, window=8.0, tau=0.6)
    plan = sched.plan(0.0, 20.2, -10.06, -1.486, 0.0, [Leg("rotate", th1=0.0)])
    assert all(res != ("V14/A", 29) for res, _s, _e in plan.claims)


def test_doorway_gating_skipped_when_drp_priority_or_mutual_wait(world):
    """Live AMR_3/AMR_7 bug: doorway gating must not freeze a robot with DRP pass priority
    or one already in a mutual wait with the station occupant."""
    site, graph = world
    from nrda_fleet.agent import EdgeAgent
    from nrda_fleet.allocation import StationDistances
    from nrda_fleet.bus import ClaimMsg, RobotStateMsg
    from nrda_fleet.deadlock import Move

    ag = EdgeAgent("AMR_3", graph, StationDistances(graph), lambda m: None, AgentConfig(), "REST_E1")
    ag.pose = (26.53, 7.20, -3.10)
    ag.station = None
    ag.goal = "overflow_induct_3"
    ag.mode = "to_pickup"
    ag.t = 100.0
    ag._go("overflow_induct_3", "to_pickup")
    full_legs = list(ag.legs)
    assert len(full_legs) > 0

    # AMR_7 sits inside REST_E1 and is leaving
    ag.book.on_msg(ClaimMsg("AMR_7", 100.0, 1, 2, [], [("S:REST_E1", 0)]), 100.0)
    ag.peers["AMR_7"] = RobotStateMsg("AMR_7", 100.0, 26.86, 4.88, 2.37, 0.0, 0.0, "to_pickup",
                                      waiting_for=["AMR_3"])
    ag.peer_heard["AMR_7"] = 100.0

    # Mutual wait: AMR_7 is already waiting on AMR_3 -> do not gate AMR_3
    assert len(ag._legs_to_plan()) == len(full_legs)

    # Even without mutual wait, DRP pass priority overrides doorway gating
    ag.peers["AMR_7"].waiting_for = []
    ag._drp_plans["AMR_3:1000"] = DRPPlan("AMR_3:1000", "AMR_3", "D2", "AMR_3",
                                          [Move("AMR_3", "pass", 0.0, 0)], [], ["AMR_3", "AMR_7"], 1, 100.0, 120.0)
    assert len(ag._legs_to_plan()) == len(full_legs)


def test_live_congestion_cost_penalizes_stopped_waiting_peer(world):
    """Phase F1: a stopped, waiting peer on H3/B raises the cost of that edge when live_congestion=True."""
    site, graph = world
    from nrda_fleet.agent import EdgeAgent
    from nrda_fleet.allocation import StationDistances
    from nrda_fleet.bus import RobotStateMsg

    ag = EdgeAgent("AMR_1", graph, StationDistances(graph), lambda m: None, AgentConfig(live_congestion=True), "REST_E1")
    ag.t = 50.0
    # Place a stopped, waiting peer on H3/B around x=5.0, y=-0.8
    ag.peers["AMR_9"] = RobotStateMsg("AMR_9", 50.0, 5.0, -0.8, 3.14, 0.0, 0.0, "to_pickup", waiting_for=["AMR_4"])
    ag.peer_heard["AMR_9"] = 50.0
    cost_on = ag._cost_fn()
    edge = next(e for es in graph.edges.values() for e in es
                if e.kind == "move" and e.line == "H3" and e.lane == "B"
                and min(graph.points[e.src[0]].x, graph.points[e.dst[0]].x) <= 5.0
                <= max(graph.points[e.src[0]].x, graph.points[e.dst[0]].x))
    assert cost_on(edge) >= 6.0

    # With live_congestion=False, original cost is preserved (0.0 extra)
    ag.cfg.live_congestion = False
    assert ag._cost_fn()(edge) == 0.0


def test_moving_approach_reroute_respects_cooldown(world):
    """Phase F1: moving-approach reroute fires once behind a stopped queue and respects the 4 s cooldown."""
    site, graph = world
    from nrda_fleet.agent import EdgeAgent
    from nrda_fleet.allocation import StationDistances
    from nrda_fleet.bus import RobotStateMsg
    from nrda_fleet.scheduler import Plan, Wait
    from nrda_fleet.trajectory import Leg

    ag = EdgeAgent("AMR_15", graph, StationDistances(graph), lambda m: None, AgentConfig(live_congestion=True), "REST_E1")
    ag.pose = (-2.0, -0.8, 3.14)
    ag.v = 1.0
    ag.station = None
    ag.goal = "P03"
    ag.mode = "to_pickup"
    ag.t = 50.0
    ag.peers["AMR_17"] = RobotStateMsg("AMR_17", 50.0, -6.0, -0.8, 3.14, 0.0, 0.0, "to_pickup", waiting_for=["AMR_19"])
    ag.peer_heard["AMR_17"] = 50.0
    ag.legs = [Leg("move", -8.0, -0.8)]
    plan = Plan(traj=None, claims=[], waits=[Wait(u=4.0, until=60.0, res=("H3/B", 42), blockers=("AMR_17",), t_start=54.0)])

    ag._handle_waits(50.0, plan)
    first_reroutes = ag.stats.reroutes
    assert first_reroutes == 1

    # Immediate repeat within 4.0 s cooldown must NOT reroute again
    ag.v = 1.0
    ag._handle_waits(51.5, plan)
    assert ag.stats.reroutes == first_reroutes


def test_green_wave_scales_approach_instead_of_stopping(world):
    """Phase F3: a short crossing conflict ahead slows the approach smoothly instead of inserting a wait."""
    _site, graph = world
    from nrda_fleet.bus import ClaimMsg
    from nrda_fleet.claims import ClaimBook
    from nrda_fleet.scheduler import Scheduler
    from nrda_fleet.trajectory import Leg

    book = ClaimBook("AMR_2")
    book.contended = False
    book.on_msg(ClaimMsg("AMR_1", 0.0, 1, 3, [("H3/A", 50, 0.0, 4.0, 0.0)], []), 0.0)
    ln = graph.lines["H3"]
    y = ln.lane_y("A") + ln.origin[1]
    x0 = ln.origin[0] + 18.0
    x1 = ln.origin[0] + 28.0
    p_off = Scheduler(graph, book, window=8.0, tau=0.6, green_wave=False).plan(0.0, x0, y, 0.0, 0.0, [Leg("move", x1, y)])
    p_on = Scheduler(graph, book, window=8.0, tau=0.6, green_wave=True).plan(0.0, x0, y, 0.0, 0.0, [Leg("move", x1, y)])
    assert len(p_off.waits) >= 1
    assert p_on.waits == []


def test_green_wave_falls_back_to_wait_on_long_block(world):
    """Phase F3: when a crossing is blocked longer than 4.0 s, fall back cleanly to Leg('wait')."""
    _site, graph = world
    from nrda_fleet.bus import ClaimMsg
    from nrda_fleet.claims import ClaimBook
    from nrda_fleet.scheduler import Scheduler
    from nrda_fleet.trajectory import Leg

    book = ClaimBook("AMR_2")
    book.on_msg(ClaimMsg("AMR_1", 0.0, 1, 3, [("H3/A", 50, 0.0, 18.0, 0.0)], []), 0.0)
    sched = Scheduler(graph, book, window=8.0, tau=0.6, green_wave=True)
    ln = graph.lines["H3"]
    y = ln.lane_y("A") + ln.origin[1]
    x0 = ln.origin[0] + 18.0
    x1 = ln.origin[0] + 28.0
    plan = sched.plan(0.0, x0, y, 0.0, 0.0, [Leg("move", x1, y)])
    assert len(plan.waits) >= 1


def test_classify_opposing_lanes_with_follower():
    # Opposing traffic on VE with a follower queued on H5
    amr7 = m("AMR_7", 23.57, 11.16, th=math.pi / 2, lane="VE/A")
    amr14 = m("AMR_14", 23.57, 14.11, th=-math.pi / 2, lane="VE/B")
    amr2 = m("AMR_2", 22.18, 14.60, th=0.0, lane="H5/A")
    kind, why = classify([amr7, amr14, amr2], False)
    assert kind == "D2"


def test_single_file_corridor_deadlock_reroutes_opposing():
    # Standoff in VE: AMR_14 must reroute, not back off
    amr7 = m("AMR_7", 23.57, 11.16, th=math.pi / 2, lane="VE/A", prio=2)
    amr14 = m("AMR_14", 23.57, 14.11, th=-math.pi / 2, lane="VE/B", prio=2)
    grp = [amr7, amr14]
    plan = make_plan(grp, {x.rid: x for x in grp}, "AMR_7", 1, 0.0, False, NO_STATIC, L, W)
    assert plan.kind == "D2"
    assert plan.priority == "AMR_7"
    mv14 = plan.move_of("AMR_14")
    assert mv14 is not None and mv14.action == "reroute"



def test_captured_crossing_uses_feasible_reverse_when_preferred_yielder_is_boxed_in():
    """Live 301 s: AMR_17 cannot reverse into the rack; AMR_11 has room behind it."""
    from nrda_fleet.site import Site
    from visison.geometry import OrientedBox, boxes_overlap
    site = Site.load()
    a = m("AMR_11", 4.55, -9.99, th=-.021, core=True,
          path=((5.05, -10.), (6.2, -10.), (7.4, -10.)))
    b = m("AMR_17", 6., -9.13, th=2.38, core=True, lane="",
          path=((3.9, -8.8), (2.7, -8.8), (2.7, -10.)))
    a.waiting_for, b.waiting_for = (b.rid,), (a.rid,)
    plan = make_plan([a, b], {a.rid:a, b.rid:b}, a.rid, 1, 301., False,
                     lambda x,y,th: bool(site.body_hits(x,y,th,.05)), L, W)
    assert plan.priority == b.rid
    move = plan.move_of(a.rid)
    assert move.action == "backoff" and 0 < move.dist <= 3.
    # Verify every reverse sample against the map and the final body against
    # the other robot's intended passage, independently of plan acceptance.
    for k in range(1, 101):
        d = move.dist*k/100
        assert not site.body_hits(a.x-d*math.cos(a.th),a.y-d*math.sin(a.th),a.th,.05)
    after = OrientedBox(a.x-move.dist*math.cos(a.th),a.y-move.dist*math.sin(a.th),L,W,a.th)
    assert not any(boxes_overlap(after, box) for box in corridor(b,L,W))


def _make_test_agent(world, rid: str, publish, cfg=None, start_station: str = "P10"):
    _site, graph = world
    from nrda_fleet.agent import AgentConfig, EdgeAgent
    from nrda_fleet.allocation import StationDistances
    return EdgeAgent(rid, graph, StationDistances(graph), publish, cfg or AgentConfig(), start_station)


def test_drp_reroute_backs_off_when_rotation_guard_active(world):
    """DRP reroute backs off instead of looping on an in-place rotation blocked by rotation guard."""
    from nrda_fleet.deadlock import DRPPlan, Move

    ag = _make_test_agent(world, "AMR_20", lambda _m: None)
    ag.pose = (20.23, -14.57, -1.15)
    ag.mode = "to_pickup"
    ag.goal = "P10"
    ag.t = 10.0
    ag._last_safety_reason = "rotation guard"
    calls = []
    ag._back_off = lambda t, dist=1.2: calls.append(("backoff", t, dist)) or True
    ag._reroute = lambda reason="": calls.append(("reroute", reason))

    plan = DRPPlan("AMR_9:4207", "AMR_9", "D2", "AMR_9", [Move("AMR_20", "reroute")],
                   [], ["AMR_9", "AMR_20"], 1, 0.0, 20.0)
    ag._drp_on_plan(plan)
    assert calls == [("backoff", 10.0, 0.8)]


def test_handle_waits_reroutes_on_infinite_obstacle_wait(world):
    """When L2 declines an unmapped obstacle and the scheduler holds until=inf, reroute immediately."""
    from nrda_fleet.agent import AgentConfig
    from nrda_fleet.scheduler import Plan, Wait

    ag = _make_test_agent(world, "AMR_11", lambda _m: None, cfg=AgentConfig(bypass=False))
    ag.pose = (-13.57, -2.27, 0.0)
    ag.v = 0.0
    ag.mode = "to_drop"
    ag.goal = "drop_1"
    ag.t = 100.0
    ag.known_obstacles["lidar:AMR_11:1"] = (-13.0, -2.27, 1.0, 1.0)
    ag._wait_since = 96.5  # waited = 3.5 s: past L2 grace, well below 20.0 s

    forbidden = []
    reroutes = []
    ag._forbid_resource = lambda k, i: forbidden.append((k, i))
    ag._back_off = lambda t, dist=1.2: False
    ag._reroute = lambda reason="": reroutes.append(reason)

    plan = Plan([], [], [Wait(0.0, math.inf, ("H3/A", 33), ("lidar:AMR_11:1",))])
    ag._handle_waits(100.0, plan)
    assert forbidden == [("H3/A", 33)]
    assert len(reroutes) == 1
    assert "lidar:AMR_11:1" in reroutes[0]


def test_collision_recover_clears_nearby_self_phantom_obstacle(world):
    """_collision_recover clears nearby lidar:{self.rid}:* obstacles and broadcasts obstacle_cleared."""
    from nrda_fleet.bus import AlertMsg

    sent = []
    ag = _make_test_agent(world, "AMR_11", sent.append)
    ag.pose = (-13.57, -2.27, 0.0)
    ag.mode = "to_drop"
    ag.paused = True
    ag._collision_pause = 80.0
    ag.points_body = None
    ag.known_obstacles["lidar:AMR_11:1"] = (-13.0, -2.27, 1.0, 1.0)
    ag.known_obstacles["lidar:AMR_11:2"] = (-5.0, -2.27, 1.0, 1.0)  # far away: keep
    ag.known_obstacles["lidar:AMR_3:1"] = (-13.1, -2.27, 1.0, 1.0)   # other robot: keep
    ag._obstacle_seen["lidar:AMR_11:1"] = 80.0

    ag._collision_recover(83.0)
    assert "lidar:AMR_11:1" not in ag.known_obstacles
    assert "lidar:AMR_11:2" in ag.known_obstacles
    assert "lidar:AMR_3:1" in ag.known_obstacles
    assert any(isinstance(m, AlertMsg) and m.kind == "obstacle_cleared" and m.target == "lidar:AMR_11:1"
               for m in sent)


def test_drp_timeout_after_rung_3_attempts_autonomous_recovery(world):
    """DRP escalation after rung 3 still emits drp_escalated and triggers autonomous backoff/reroute."""
    from nrda_fleet.bus import AlertMsg
    from nrda_fleet.deadlock import DRPPlan, Move

    sent = []
    ag = _make_test_agent(world, "AMR_20", sent.append)
    ag.pose = (20.23, -14.57, -1.15)
    ag.mode = "to_pickup"
    ag.goal = "P10"
    ag.t = 200.0
    calls = []
    ag._escape_move = lambda t, dist=0.8: calls.append(("backoff", t, dist)) or False
    ag._reroute = lambda reason="": calls.append(("reroute", reason))

    plan = DRPPlan("AMR_9:99", "AMR_9", "D2", "AMR_9", [Move("AMR_20", "reroute")],
                   [], ["AMR_9", "AMR_20"], 3, 180.0, 200.0)
    ag._drp_plans[plan.epoch] = plan
    ag._drp_timeout(plan, 200.0, announce=True)

    assert any(isinstance(m, AlertMsg) and m.kind == "drp_escalated" for m in sent)
    assert calls[0] == ("backoff", 200.0, 0.8)
    assert calls[1][0] == "reroute"
    assert ag._drp_cooldown[frozenset(("AMR_9", "AMR_20"))] == 220.0
