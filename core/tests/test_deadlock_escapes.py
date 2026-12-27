"""Regression tests for the 7 deadlock/freeze escape fixes."""

from __future__ import annotations

import math
from types import SimpleNamespace

from nrda_fleet import standoff as l2b
from nrda_fleet.agent import CYCLE_SETTLE, AgentConfig, EdgeAgent
from nrda_fleet.allocation import StationDistances
from nrda_fleet.bus import RobotStateMsg
from nrda_fleet.deadlock import DRPPlan, Move
from nrda_fleet.lane_graph import LaneGraph
from nrda_fleet.site import Site


def _make_agent(rid: str = "AMR_1", x: float = -29.11, y: float = 7.19, th: float = -2.404) -> EdgeAgent:
    site = Site.load()
    g = LaneGraph.load_or_build(site)
    ag = EdgeAgent(rid, g, StationDistances(g), lambda _m: None, AgentConfig(), site.robots[rid], 1.0, None)
    ag.pose = (x, y, th)
    ag.v = ag.w = 0.0
    ag.t = 500.0 + CYCLE_SETTLE + 1.0
    ag.mode = "to_pickup"
    ag.goal = "overflow_induct_3"
    ag.station = None
    return ag


def _peer(ag: EdgeAgent, rid: str, x: float, y: float, waiting_for=(), mode: str = "to_drop") -> None:
    ag.peers[rid] = RobotStateMsg(rid, ag.t, x, y, 0.0, 0.0, 0.0, mode, 1.0, "", "HEALTHY",
                                  "", "", "", 0.0, [], list(waiting_for), "")
    ag.peer_heard[rid] = ag.t


def test_escape_move_falls_back_when_booking_backoff_fails():
    ag = _make_agent()
    ag._back_off = lambda _t, _dist=1.2: False
    ok = ag._escape_move(ag.t, 0.8)
    assert ok is True
    assert len(ag.legs) == 1
    assert ag.legs[0].tag == "backoff"
    assert ag._backed_off is True


def test_escape_move_tries_forward_when_reverse_is_blocked_by_peer_body():
    ag = _make_agent("AMR_3", x=-29.11, y=7.19, th=-2.404)
    ag._back_off = lambda _t, _dist=1.2: False
    bx = ag.pose[0] - 0.4 * math.cos(ag.pose[2])
    by = ag.pose[1] - 0.4 * math.sin(ag.pose[2])
    _peer(ag, "AMR_14", bx, by, ["AMR_3"])
    ok = ag._escape_move(ag.t, 0.8)
    assert ok is True
    assert ag.legs[0].reverse is False


def test_drp_supervise_honors_backoff_distance_when_met():
    ag = _make_agent("AMR_4", x=25.46, y=-23.37, th=0.0)
    ag.waiting_for = []
    _peer(ag, "AMR_19", 26.71, -21.30, [])
    plan = DRPPlan(
        epoch="AMR_4:5000",
        coordinator="AMR_4",
        kind="D3",
        members=["AMR_4", "AMR_19"],
        priority="AMR_4",
        moves=[Move("AMR_19", "backoff", 1.2)],
        zone=[],
        rung=1,
        t_plan=500.0,
        expires=600.0,
        reason="test",
    )
    ag._drp_mine = plan
    ag._drp_prio_start = (25.46, -23.37)
    ag._drp_member_starts = {"AMR_4": (25.46, -23.37), "AMR_19": (26.71, -22.56)}
    ag._drp_supervise(ag.t)
    assert ag._drp_mine is None


def test_drp_tick_retries_after_cooldown_despite_escalated_signature():
    ag = _make_agent("AMR_4", x=25.46, y=-23.37, th=0.0)
    ag.legs = [SimpleNamespace(kind="move", x1=26.0, y1=-23.37, th1=0.0, reverse=False, v_max=None, duration=0.0, tag="")]
    ag.waiting_for = ["AMR_19"]
    _peer(ag, "AMR_19", 26.71, -22.56, ["AMR_4"])
    key = frozenset({"AMR_4", "AMR_19"})
    ag._drp_escalated[key] = ag._group_signature(key)
    ag._drp_cooldown[key] = ag.t - 1.0  # cooldown already elapsed
    ag._cycle_since[("AMR_19", "AMR_4")] = ag.t - 10.0
    ag._cycle_since[("AMR_4", "AMR_19")] = ag.t - 10.0
    ag._drp_tick(ag.t)
    assert key not in ag._drp_escalated


def test_go_preserves_wait_since_on_same_goal_reroute():
    ag = _make_agent("AMR_19", x=25.5, y=-20.9, th=-1.57)
    ag.goal = "drop_3"
    ag._wait_since = 88.0
    assert ag._go("drop_3", "to_drop") is True
    assert ag._wait_since == 88.0
    assert ag._go("drop_2", "to_drop") is True
    assert ag._wait_since is None


def test_standoff_exhaustion_hands_control_back_to_l3():
    reroutes = []
    ag = SimpleNamespace(
        standoff=l2b.StandoffState(),
        book=SimpleNamespace(extra={"c": 1}),
        plan=None,
        _l2_retry=0.0,
        _reroute=lambda why: reroutes.append(why),
        _forbid_resource=lambda _k, _i: None,
    )
    ag.standoff.obstacle = "obs1"
    ag.standoff.attempt = l2b.MAX_ATTEMPTS
    session = SimpleNamespace(obstacle_id="obs1", gave_up="")
    assert l2b.request(ag, session, 50.0) is False
    assert session.gave_up == f"standoff exhausted {l2b.MAX_ATTEMPTS} attempts"
    assert ag._l2_retry == 65.0
    assert ag.book.extra == {}
    assert len(reroutes) == 1


def test_drp_hold_skipped_and_released_on_transitive_wait():
    ag = _make_agent("AMR_1", x=-29.09, y=-2.52, th=0.0)
    _peer(ag, "AMR_3", -30.36, -4.35, ["AMR_4"], mode="to_park")
    _peer(ag, "AMR_4", -27.88, -3.69, ["AMR_1"], mode="to_pickup")
    # 1) _drp_on_plan skips hold when priority robot waits on us via a 2-hop chain
    plan = DRPPlan(
        epoch="AMR_1:5808",
        coordinator="AMR_1",
        kind="D4",
        members=["AMR_1", "AMR_3", "AMR_4"],
        priority="AMR_3",
        moves=[Move("AMR_1", "hold", 0.0)],
        zone=[],
        rung=1,
        t_plan=ag.t,
        expires=ag.t + 20.0,
        reason="test",
    )
    ag._drp_on_plan(plan)
    assert ag._drp_prio_rid == ""
    assert ag._drp_hold_until == 0.0
    # 2) _drp_tick releases an already-active hold once the transitive wait appears
    ag._drp_prio_rid = "AMR_3"
    ag._drp_hold_until = ag.t + 20.0
    ag._drp_tick(ag.t)
    assert ag._drp_prio_rid == ""
    assert ag._drp_hold_until == 0.0
