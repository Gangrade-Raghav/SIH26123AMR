"""Regressions for independently reproduced December 2026 audit failures."""
import math
import pytest
from nrda_fleet.bus import CommProfile, ControlMsg
from nrda_fleet.health import FaultState
from nrda_fleet.waitgraph import WaitForGraph
from nrda_fleet.safety_monitor import Body, SafetyTruth
from nrda_fleet.geom import BoxIndex
from nrda_fleet.site import Site
from nrda_fleet.lane_graph import LaneGraph
from nrda_fleet.sim2d import Sim2D
from nrda_fleet.tasks import generate_workload
from visison.arbiter import Source

def test_packet_loss_stationary_calibration():
    for loss in (0,.01,.2,.5,.8,.99,1):
        p=CommProfile.lossy(loss)
        share=p.p_good_to_bad/(p.p_good_to_bad+p.p_bad_to_good)
        assert math.isclose((1-share)*p.p_loss_good+share*p.p_loss_bad,loss,abs_tol=1e-12)

def test_wait_graph_multiple_cycles_same_vertices():
    g=WaitForGraph()
    for a,b in [('A','B'),('B','A'),('A','C'),('C','B'),('B','C'),('C','A')]:
        g.add_wait(a,b,(0,0),0,0)
    assert {tuple(c) for c in g.find_cycles()}=={('A','B'),('A','C'),('B','C'),('A','B','C'),('A','C','B')}

def test_unknown_fault_blocks_motion():
    assert not FaultState.from_str('invalid_fault_name').can_move

def test_diverging_robots_not_near_miss():
    s=SafetyTruth(BoxIndex([]))
    assert not s.check(1,[Body('A',0,0,0,-.1),Body('B',1.25,0,0,.1)])
    assert any(e.level=='NEAR_MISS' for e in s.check(2,[Body('A',0,0,0,.1),Body('B',1.25,0,0,-.1)]))

def test_pause_survives_estop_release_while_moving():
    s=Site.load();g=LaneGraph.load_or_build(s)
    sim=Sim2D(s,g,robots=3,seed=99,lidar=True,beams=271)
    tasks=generate_workload({n:v.station for n,v in g.stations.items()},1,0,99,t0=0)
    tasks[0].assign_to='AMR_1';sim.add_tasks(tasks)
    r=sim.robots['AMR_1'];sim.run(12);assert abs(r.v)>.1
    sim.control(ControlMsg(sim.t,'pause','AMR_1'));sim.run(3)
    sim.control(ControlMsg(sim.t,'estop','AMR_1'));sim.run(1)
    p=(r.x,r.y);sim.control(ControlMsg(sim.t,'release_estop','AMR_1'));sim.run(8)
    assert r.agent.paused and not r.agent.estop
    assert r.agent.arbiter.holder(sim.t)==Source.OPERATOR
    assert math.dist(p,(r.x,r.y))<.01

def test_task_custody_releases_only_unpicked_order():
    from nrda_fleet.allocation import Allocator, StationDistances
    s=Site.load();g=LaneGraph.load_or_build(s)
    alloc=Allocator('AMR_1',StationDistances(g))
    tasks=generate_workload({n:v.station for n,v in g.stations.items()},2,0,99,t0=0)
    for task in tasks:
        alloc.add_task(task.task_id,task.pickup,task.dropoff,task.priority,task.deadline)
    a,b=[task.task_id for task in tasks]
    alloc.observe_active(a,'AMR_2')
    assert a in alloc.active and a not in alloc.done and a not in alloc.tasks
    assert not alloc.release_active(a,'AMR_3')
    assert alloc.release_active(a,'AMR_2') and a in alloc.tasks
    alloc.observe_active(b,'AMR_2',picked=True)
    assert not alloc.release_active(b,'AMR_2')
    alloc.finish(b)
    assert b in alloc.done and b not in alloc.active

@pytest.mark.parametrize('task_admission', [False, True])
def test_explicit_pre_pickup_fault_releases_order(task_admission):
    s=Site.load();g=LaneGraph.load_or_build(s)
    sim=Sim2D(s,g,robots=3,seed=3,lidar=True,beams=271,task_admission=task_admission)
    tasks=generate_workload({n:v.station for n,v in g.stations.items()},1,0,3,t0=0)
    sim.add_tasks(tasks);sim.run(8)
    first=next(e for e in sim.task_events if e.status=='in_progress')
    sim.control(ControlMsg(sim.t,'fault',first.robot_id,'MOTION_FAILURE'));sim.run(8)
    assert any(e.status=='released' and e.robot_id==first.robot_id for e in sim.task_events)
    assert any(e.status=='in_progress' and e.robot_id!=first.robot_id for e in sim.task_events)

def test_online_wait_graph_dense_fleet_is_bounded():
    g=WaitForGraph()
    nodes=[str(i) for i in range(20)]
    for a in nodes:
        for b in nodes:
            if a!=b:
                g.add_wait(a,b,(0,0),0,0)
    cycles=g.cycle_witnesses(through='0')
    assert len(cycles)==19
    assert all('0' in c for c in cycles)

def test_mission_engagement_is_not_motion():
    from nrda_fleet.metrics import FleetLedger
    from nrda_fleet.bus import RobotStateMsg
    ledger=FleetLedger()
    for t,v in [(0.,0.),(1.,0.),(2.,.5)]:
        ledger.on_message(RobotStateMsg('AMR_1',t,0.,0.,0.,v,0.,mode='to_pickup'))
    k=ledger.kpis()
    assert k['mission_engaged_pct']==100.
    assert k['mission_moving_pct']==50.

def test_active_event_before_order_preserves_custody():
    from nrda_fleet.allocation import Allocator, StationDistances
    site=Site.load();g=LaneGraph.load_or_build(site)
    alloc=Allocator('AMR_1',StationDistances(g))
    task=generate_workload({n:v.station for n,v in g.stations.items()},1,0,99,t0=0)[0]
    alloc.observe_active(task.task_id,'AMR_2')
    alloc.add_task(task.task_id,task.pickup,task.dropoff,task.priority,task.deadline)
    assert task.task_id not in alloc.tasks
    assert alloc.release_active(task.task_id,'AMR_2')
    assert alloc.task(task.task_id)['pickup_station']==task.pickup

def test_crossing_orca_includes_converging_not_parked_peers():
    from nrda_fleet.bus import RobotStateMsg
    s=Site.load();g=LaneGraph.load_or_build(s)
    sim=Sim2D(s,g,robots=3,lidar=False)
    agent=sim.robots['AMR_1'].agent
    agent.pose=(0.,0.,0.);agent.v=1.;agent.t=1.
    agent.peers={'AMR_2':RobotStateMsg('AMR_2',1.,1.5,1.5,-math.pi/2,1.,0.),
                 'AMR_3':RobotStateMsg('AMR_3',1.,1.5,-1.5,math.pi/2,0.,0.)}
    agent.peer_heard={'AMR_2':1.,'AMR_3':1.}
    _,neighbors,_,_=agent._orca_inputs(agent.rid,1.,None)
    assert [n.agent_id for n in neighbors]==['AMR_2']
