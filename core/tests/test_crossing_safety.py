"""Crossing safety checks, including the independently confirmed seed-44 poses."""
import math

import pytest

from nrda_fleet.safety import crossing_conflict_time
from nrda_fleet.bus import RobotStateMsg
from nrda_fleet.site import Site
from nrda_fleet.lane_graph import LaneGraph
from nrda_fleet.sim2d import Sim2D


def test_perpendicular_arrival_before_current_lane_band_overlap():
    # Equal square bodies reach the shared crossing after two seconds, but
    # their edges touch after one second. Current lateral bands are separate.
    assert crossing_conflict_time((0,0,0),1,(2,2,-math.pi/2),1,1,1,0) == pytest.approx(1)


def test_different_arrival_intervals_do_not_conflict():
    assert math.isinf(crossing_conflict_time((0,0,0),1,(2,10,-math.pi/2),1,1,1,0))


def test_diverging_crossing_peer_does_not_brake():
    assert math.isinf(crossing_conflict_time((0,0,0),1,(-2,2,math.pi/2),1,1,1,0))


def test_recorded_seed44_approach_requires_braking_before_contact():
    site=Site.load()
    sim=Sim2D(site,LaneGraph.load_or_build(site),robots=2,lidar=False)
    a=sim.robots['AMR_1'].agent
    a.pose=(20.2,1.2119442524,-math.pi/2)
    a.v=1.1015962531
    a.peers={'AMR_2':RobotStateMsg('AMR_2',229.5,22.2346523574,-.7923024853,-3.1328168721,.9533913038,0.)}
    a.peer_heard={'AMR_2':229.5}
    assert a._crossing_risk(229.5) is not None
    # This same peer's old position must not be used as fresh evidence.
    assert a._crossing_risk(231.) is None


def test_far_parked_perpendicular_peer_is_not_a_crossing_conflict():
    assert math.isinf(crossing_conflict_time((0,0,0),1,(2,2,math.pi/2),0,1,1,.15))
