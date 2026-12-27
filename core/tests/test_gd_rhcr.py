"""Unit tests for Phase Series G: G1 (admission control + perception hygiene),
G2 (decentralized PIBT-TP), and G3 (GD-RHCR local windowed conflict resolution)."""

from __future__ import annotations

import pytest

from nrda_fleet.agent import AgentConfig, EdgeAgent
from nrda_fleet.allocation import StationDistances
from nrda_fleet.bus import ClaimMsg, RobotStateMsg
from nrda_fleet.claims import Claim, ClaimBook
from nrda_fleet.gd_rhcr import (
    MemberState,
    RHCRPlan,
    elect_leader,
    find_conflict_group,
    solve_group,
)
from nrda_fleet.lane_graph import LaneGraph
from nrda_fleet.site import Site


@pytest.fixture(scope="module")
def world():
    site = Site.load()
    return site, LaneGraph.build(site)


def _agent(world, rid: str, cfg: AgentConfig | None = None, start: str | None = None) -> EdgeAgent:
    _site, graph = world
    return EdgeAgent(rid, graph, StationDistances(graph), lambda _m: None, cfg or AgentConfig(),
                     start or next(iter(graph.stations)))


# ---------------------------------------------------------------- Phase G1

def test_pack_zone_cap_holds_third_robot_in_bay(world):
    ag = _agent(world, "AMR_3", AgentConfig(pack_zone_cap=2))
    ag.alloc.task = lambda tid: {"task_id": tid, "pickup_station": "P01", "dropoff_station": "packing_induct_3"}
    ag._task_stations["T1"] = ("P01", "packing_induct_1")
    ag._task_stations["T2"] = ("P02", "packing_induct_2")
    ag.t = 10.0
    ag.peers["AMR_1"] = RobotStateMsg("AMR_1", 10.0, 0.0, 0.0, 0.0, 0.0, 0.0, mode="to_drop", task_id="T1", goal="packing_induct_1")
    ag.peer_heard["AMR_1"] = 10.0
    assert ag._station_has_room("T3") is True  # 1/2
    ag.peers["AMR_2"] = RobotStateMsg("AMR_2", 10.0, 0.0, 0.0, 0.0, 0.0, 0.0, mode="to_drop", task_id="T2", goal="packing_induct_2")
    ag.peer_heard["AMR_2"] = 10.0
    assert ag._station_has_room("T3") is False  # 2/2 cap reached across pack corner


def test_near_floor_box_filters_static_box(world):
    ag = _agent(world, "AMR_1")
    old = ag.site.floor_boxes.get("box_test")
    ag.site.floor_boxes["box_test"] = (8.55, -8.80, 0.0, 0.8, 0.8)
    try:
        assert ag._near_floor_box(8.60, -8.82, pad=0.30) is True
        assert ag._near_floor_box(0.0, 0.0, pad=0.30) is False
    finally:
        if old is None:
            ag.site.floor_boxes.pop("box_test", None)
        else:
            ag.site.floor_boxes["box_test"] = old


# ---------------------------------------------------------------- Phase G2

def test_pibt_tp_dead_end_exit_beats_entering_traffic():
    eff = {"AMR_1": 12, "AMR_2": 2}  # AMR_1 exiting bay (+10), AMR_2 entering
    b1 = ClaimBook("AMR_1", priority=lambda: 2, pibt_priority=lambda r: eff[r])
    b2 = ClaimBook("AMR_2", priority=lambda: 2, pibt_priority=lambda r: eff[r])
    b1.on_msg(ClaimMsg("AMR_2", 0.0, 1, 2, [("H3/A", 10, 0.0, 4.0, 0.0)], []), 0.0)
    b2.on_msg(ClaimMsg("AMR_1", 0.0, 1, 2, [("H3/A", 10, 0.0, 4.0, 1.0)], []), 0.0)
    # Despite newer claim stamp (1.0 vs 0.0), exiting AMR_1 wins via PIBT-TP
    assert b1._wins(Claim("H3/A", 10, 0.0, 4.0, 1.0), "AMR_2", Claim("H3/A", 10, 0.0, 4.0, 0.0), 2) is True
    assert b2._wins(Claim("H3/A", 10, 0.0, 4.0, 0.0), "AMR_1", Claim("H3/A", 10, 0.0, 4.0, 1.0), 2) is False


def test_pibt_tp_inheritance_is_cycle_safe(world):
    ag = _agent(world, "AMR_1", AgentConfig(pibt_tp=True))
    ag.t = 10.0
    ag.waiting_for = ["AMR_2"]
    ag.peers["AMR_2"] = RobotStateMsg("AMR_2", 10.0, 0.0, 0.0, 0.0, 0.0, 0.0, mode="to_drop", task_id="T2", goal="P02", waiting_for=["AMR_1"])
    ag.peer_heard["AMR_2"] = 10.0
    # Must terminate cleanly even with a mutual waiting cycle
    assert isinstance(ag._effective_priority("AMR_1"), int)
    assert isinstance(ag._effective_priority("AMR_2"), int)


# ---------------------------------------------------------------- Phase G3

def test_find_conflict_group_transitive_and_capped():
    states = {
        "AMR_1": MemberState("AMR_1", 2, False, False, 0.0, (("H2/A", 10, 1.0, 3.0),)),
        "AMR_2": MemberState("AMR_2", 2, False, False, 0.0, (("H2/A", 10, 2.0, 4.0), ("H2/A", 11, 2.0, 4.0))),
        "AMR_3": MemberState("AMR_3", 2, False, False, 0.0, (("H2/A", 11, 3.0, 5.0),)),
        "AMR_9": MemberState("AMR_9", 2, False, False, 0.0, (("H5/B", 50, 1.0, 3.0),)),
    }
    grp = find_conflict_group("AMR_1", states, now=0.0, horizon_s=10.0, max_group=5)
    assert grp == ["AMR_1", "AMR_2", "AMR_3"]
    assert elect_leader(grp) == "AMR_1"
    assert find_conflict_group("AMR_9", states, now=0.0) == []


def test_solve_group_assigns_yield_and_reroute_and_roundtrips_json():
    states = [
        MemberState("AMR_2", 3, True, True, 0.0, (("H2/B", 75, 1.0, 6.0),)),
        MemberState("AMR_5", 2, False, False, 0.0, (("H2/B", 75, 1.5, 4.0),)),
        MemberState("AMR_8", 2, False, False, 0.0, (("H2/B", 75, 5.0, 7.0),)),
    ]
    plan = solve_group(states, now=0.0, horizon_s=10.0)
    assert plan.leader == "AMR_2"
    assert plan.directive_of("AMR_2").action == "pass"
    # AMR_5 overlaps AMR_2 with delay = 6.0 - 1.5 = 4.5 s (> 4.0 s) -> proactive reroute
    assert plan.directive_of("AMR_5").action == "reroute"
    assert plan.directive_of("AMR_5").avoid_res == ("H2/B", 75)
    # AMR_8 overlaps AMR_2 with delay = 6.0 - 5.0 = 1.0 s (<= 4.0 s) -> short yield
    assert plan.directive_of("AMR_8").action == "yield"
    # JSON wire round-trip
    rt = RHCRPlan.from_json(plan.to_json())
    assert rt == plan


def test_go_park_prefers_assigned_home_station(world):
    ag = _agent(world, "AMR_4", start="REST_W6")
    goals = []
    ag._go = lambda name, mode: goals.append((name, mode))
    ag.t = 10.0
    ag._go_park()
    assert goals == [("REST_W6", "to_park")]
    # If another peer occupies/targets home_station, fall back to a free bay
    ag.peers["AMR_9"] = RobotStateMsg("AMR_9", 10.0, 0.0, 0.0, 0.0, 0.0, 0.0, mode="parked", station="REST_W6")
    ag.peer_heard["AMR_9"] = 10.0
    goals.clear()
    ag._go_park()
    assert len(goals) == 1 and goals[0][1] == "to_park" and goals[0][0] != "REST_W6"


def test_gd_rhcr_skips_reroute_near_goal_station(world):
    from nrda_fleet.gd_rhcr import Directive, RHCRPlan

    ag = _agent(world, "AMR_12", start="REST_E1")
    gst = ag.site.stations["REST_E1"]
    ag.goal = "REST_E1"
    ag.mode = "to_park"
    ag.t = 100.0
    ag.pose = (gst.x - 1.8, gst.y + 0.5, 0.0)  # within 2.5 m of REST_E1
    calls = []
    ag._forbid_resource = lambda k, i: calls.append(("forbid", k, i))
    ag._reroute = lambda reason="": calls.append(("reroute", reason))
    plan = RHCRPlan("rhcr:AMR_9:1000", "AMR_9", ("AMR_9", "AMR_12"), 100.0, 104.0,
                    (Directive("AMR_9", "pass"), Directive("AMR_12", "reroute", 8.7, ("VE/A", 61))))
    ag._gd_rhcr_on_plan(plan)
    assert calls == []
