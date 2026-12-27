"""Adversarial task-admission tests for a fixed roster in one fleet run."""
from nrda_fleet.ownership import TaskAuthority
import pytest

MEMBERS = ('AMR_1', 'AMR_2', 'AMR_3')

def authority(task='T1'):
    probe = TaskAuthority(MEMBERS[0], MEMBERS)
    return TaskAuthority(probe.authority(task), MEMBERS)

def test_one_owner_per_task_during_partition():
    a = authority()
    assert a.request('T1', 'AMR_1', 1)
    assert not a.request('T1', 'AMR_2', 1)
    assert a.request('T1', 'AMR_1', 1)

def test_release_before_delayed_request_retires_nonce():
    a = authority()
    assert a.release('T1', 'AMR_1', 1)
    assert not a.request('T1', 'AMR_1', 1)
    assert a.request('T1', 'AMR_2', 1)

def test_stale_release_cannot_remove_new_owner():
    a = authority()
    assert a.request('T1', 'AMR_1', 1)
    assert a.release('T1', 'AMR_1', 1)
    assert a.request('T1', 'AMR_2', 2)
    assert a.release('T1', 'AMR_1', 1)
    assert a.grants['T1'] == ('AMR_2', 2)

def test_completed_task_never_granted_again():
    a = authority()
    assert a.request('T1', 'AMR_1', 1)
    assert a.release('T1', 'AMR_1', 1, terminal=True)
    assert not a.request('T1', 'AMR_2', 2)

def test_ungranted_robot_cannot_complete_task():
    a = authority()
    assert a.request('T1', 'AMR_1', 1)
    assert not a.release('T1', 'AMR_2', 2, terminal=True)
    assert a.grants['T1'] == ('AMR_1', 1)

def test_fixed_mapping_independent_of_roster_order():
    a = TaskAuthority('AMR_1', MEMBERS)
    b = TaskAuthority('AMR_2', MEMBERS[::-1])
    assert all(a.authority(str(i)) == b.authority(str(i)) for i in range(100))

def agents():
    from nrda_fleet.site import Site
    from nrda_fleet.lane_graph import LaneGraph
    from nrda_fleet.sim2d import Sim2D
    site = Site.load()
    return Sim2D(site, LaneGraph.load_or_build(site), robots=3, lidar=False, task_admission=True)

def test_late_grant_after_release_does_not_authorize_client():
    from nrda_fleet.bus import AlertMsg
    sim = agents()
    client = sim.robots['AMR_1'].agent
    client._ownership_pending['T1'] = 1
    client._release_ownership('T1')
    client._on_ownership(AlertMsg(client.ownership.authority('T1'), 0., 'task_ownership_grant',
                                 client.rid, value=1., detail='T1'))
    assert 'T1' not in client._ownership_granted

@pytest.mark.parametrize('nonce', [float('nan'), float('inf'), 0., -1., 1.5, float(2**53)])
def test_invalid_wire_nonce_is_rejected(nonce):
    from nrda_fleet.bus import AlertMsg
    sim = agents()
    authority_id = sim.robots['AMR_1'].agent.ownership.authority('T1')
    agent = sim.robots[authority_id].agent
    agent._on_ownership(AlertMsg('AMR_1', 0., 'task_ownership_request', authority_id,
                                value=nonce, detail='T1'))
    assert not agent.ownership.grants

def test_lost_grant_retransmission_returns_same_grant():
    from nrda_fleet.bus import AlertMsg
    sim = agents()
    authority_id = sim.robots['AMR_1'].agent.ownership.authority('T1')
    agent = sim.robots[authority_id].agent
    owner = next(r for r in MEMBERS if r != authority_id)
    sent = []
    agent.publish = sent.append
    request = AlertMsg(owner, 0., 'task_ownership_request', authority_id, value=1., detail='T1')
    agent._on_ownership(request)
    agent._on_ownership(request)
    assert len(sent) == 2
    assert all(m.kind == 'task_ownership_grant' and m.value == 1. for m in sent)
    assert agent.ownership.grants['T1'] == (owner, 1)

@pytest.mark.parametrize('isolated', MEMBERS)
def test_partition_has_one_start_and_healing_makes_progress(isolated):
    from nrda_fleet.tasks import generate_workload
    sim = agents()
    tasks = generate_workload({n: v.station for n, v in sim.g.stations.items()}, 1, 0, 99, t0=0)
    sim.bus.partitions.append((0, 25, {isolated}))
    sim.add_tasks(tasks)
    sim.run(120)
    starts = [e for e in sim.task_events if e.status == 'in_progress']
    assert len(starts) == 1
    assert any(e.status == 'picked' for e in sim.task_events)
