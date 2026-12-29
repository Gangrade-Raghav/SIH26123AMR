"""Regression and unit tests for paper-v4 upgrades:
1. PC-RHCR module import & backwards-compat gd_rhcr shim.
2. latency_dedup flag avoids double-counting cfg.latency in safety.reaction/scan_age.
3. Stationary overlapping crossing peers keep the predictive crossing brake latched.
4. Undocking leg keeps charger-tower docked_at grace active in Sim2D._check_contacts.
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "core"))

from nrda_fleet import gd_rhcr, pc_rhcr  # noqa: E402
from nrda_fleet.agent import AgentConfig, EdgeAgent  # noqa: E402
from nrda_fleet.lane_graph import LaneGraph  # noqa: E402
from nrda_fleet.site import Site  # noqa: E402


def _make_agent(cfg: AgentConfig) -> EdgeAgent:
    site = Site.load()
    graph = LaneGraph.build(site)
    from nrda_fleet.allocation import StationDistances

    rid = list(site.robots)[1]  # AMR_2 so AMR_1 is strictly lower under id_key
    return EdgeAgent(rid, graph, StationDistances(graph), lambda _m: None, cfg, site.robots[rid])


def test_pc_rhcr_shim_reexports():
    assert gd_rhcr.solve_group is pc_rhcr.solve_group
    assert gd_rhcr.find_conflict_group is pc_rhcr.find_conflict_group
    assert gd_rhcr.RHCRPlan is pc_rhcr.RHCRPlan


def test_latency_dedup_prevents_double_counting():
    a_double = _make_agent(AgentConfig(latency=0.1, latency_dedup=False))
    a_dedup = _make_agent(AgentConfig(latency=0.1, latency_dedup=True))
    assert math.isclose(a_double.safety.reaction, a_dedup.safety.reaction + 0.1, rel_tol=1e-9)
    assert math.isclose(a_double.safety.scan_age, a_dedup.safety.scan_age + 0.1, rel_tol=1e-9)


def test_crossing_brake_latches_asymmetrically_on_overlap():
    ag = _make_agent(AgentConfig())
    ag.pose = (0.0, 0.0, 0.0)
    ag.v = 0.0
    # Lower ID peer overlaps -> ego (higher ID) latches brake so peer can clear.
    low_peer = "AMR_1"
    ag.peers[low_peer] = SimpleNamespace(
        robot_id=low_peer, stamp=10.0, x=0.1, y=0.05, th=math.pi / 2,
        v=0.0, w=0.0, battery=1.0, mode="to_pickup",
    )
    ag.peer_heard[low_peer] = 10.0
    hit = ag._crossing_risk(10.0)
    assert hit is not None and hit[0] == low_peer and hit[1] == 0.0

    # Higher ID peer overlaps -> ego (lower ID) is free to move out (no mutual deadlock).
    ag.peers.clear()
    ag.peer_heard.clear()
    high_peer = "AMR_99"
    ag.peers[high_peer] = SimpleNamespace(
        robot_id=high_peer, stamp=10.0, x=0.1, y=0.05, th=math.pi / 2,
        v=0.0, w=0.0, battery=1.0, mode="to_pickup",
    )
    ag.peer_heard[high_peer] = 10.0
    assert ag._crossing_risk(10.0) is None

    # Lower ID peer inside 0.15 m clearance buffer (not overlapping) -> does not deadlock.
    ag.peers.clear()
    ag.peer_heard.clear()
    ag.peers[low_peer] = SimpleNamespace(
        robot_id=low_peer, stamp=10.0, x=1.1, y=0.0, th=math.pi / 2,
        v=0.0, w=0.0, battery=1.0, mode="to_pickup",
    )
    ag.peer_heard[low_peer] = 10.0
    assert ag._crossing_risk(10.0) is None


def test_crossing_brake_ignores_far_stationary_peer():
    ag = _make_agent(AgentConfig())
    ag.pose = (0.0, 0.0, 0.0)
    ag.v = 0.0
    peer_id = "AMR_99"
    ag.peers[peer_id] = SimpleNamespace(
        robot_id=peer_id, stamp=10.0, x=5.0, y=5.0, th=math.pi / 2,
        v=0.0, w=0.0, battery=1.0, mode="to_pickup",
    )
    ag.peer_heard[peer_id] = 10.0
    assert ag._crossing_risk(10.0) is None


def test_undock_leg_preserves_docked_at_flag():
    from nrda_fleet.sim2d import Sim2D

    site = Site.load()
    graph = LaneGraph.build(site)
    sim = Sim2D(site, graph, AgentConfig(), robots=1, seed=1, lidar=False)
    rid, r = next(iter(sim.robots.items()))
    r.agent.mode = "to_pickup"
    r.agent.station = None
    r.agent.goal = "P01"
    r.agent.legs = [SimpleNamespace(tag="undock")]
    seen = {}

    def fake_check(_t, bodies, _obs):
        seen["docked_at"] = bodies[0].docked_at
        return []

    sim.truth.check = fake_check
    sim._check_contacts()
    assert seen["docked_at"] == "P01"
