"""A fresh heartbeat and a driving mode do not prove that a queue head moves."""
from test_dead_chain import _agent
from nrda_fleet.bus import RobotStateMsg
from types import SimpleNamespace
import math


def observe(a, t, x=0., th=0., v=0.):
    a.t = t
    a.on_message(RobotStateMsg('AMR_5', t, x, 0., th, v, 0., mode='to_pickup'))


def test_stationary_task_owner_is_recognized_as_a_stalled_head():
    a = _agent('AMR_2')
    a.waiting_for = ['AMR_5']
    observe(a, 1000.)
    assert a._chain_head() == ('AMR_5', 'driving')
    for t in range(1001, 1022):
        observe(a, float(t))
    assert a._chain_head() == ('AMR_5', 'stalled')


def test_reported_velocity_without_displacement_does_not_reset_progress():
    a = _agent('AMR_2')
    a.waiting_for = ['AMR_5']
    for t in range(1000, 1022):
        observe(a, float(t), v=1.)
    assert a._chain_head()[1] == 'stalled'


def test_real_translation_and_rotation_reset_the_watch():
    a = _agent('AMR_2')
    a.waiting_for = ['AMR_5']
    observe(a, 1000.)
    observe(a, 1021.)
    assert a._chain_head()[1] == 'stalled'
    observe(a, 1022., x=.4)
    assert a._chain_head()[1] == 'driving'
    observe(a, 1043., x=.4)
    assert a._chain_head()[1] == 'stalled'
    observe(a, 1044., x=.4, th=.25)
    assert a._chain_head()[1] == 'driving'


def test_stalled_head_releases_follower_to_reroute_after_timeout():
    a = _agent('AMR_2')
    a.waiting_for = ['AMR_5']
    reroutes = []
    a._reroute = reroutes.append
    for t in range(1000, 1043):
        observe(a, float(t))
        a._check_dead_chain(float(t))
    assert len(reroutes) == 1
    assert 'AMR_5' in reroutes[0] and 'stalled' in reroutes[0]
    assert not a.waiting_for


def test_healthy_working_peer_is_not_assumed_safe_to_overtake_from_a_timer_alone():
    from nrda_fleet.bypass import _stopped_blocker
    a = _agent('AMR_2')
    a.pose = (13.67,-8.8,-math.pi)
    a.goal = 'REST_W5'
    a.plan = SimpleNamespace(waits=[SimpleNamespace(blockers=['AMR_5'])])
    a.on_message(RobotStateMsg('AMR_5',a.t,11.98,-8.79,-2.947,0.,0.,mode='to_pickup'))
    line,lane = a.g.line_of(*a.pose)
    assert _stopped_blocker(a,line,lane) is None
    a.t += a.cfg.chain_timeout+1.
    a.on_message(RobotStateMsg('AMR_5',a.t,11.98,-8.79,-2.947,0.,0.,mode='to_pickup'))
    blocker = _stopped_blocker(a,line,lane)
    assert blocker is None
