import json,os,time,sys,pathlib
from nrda_fleet.agent import AgentConfig
from nrda_fleet.site import Site
from nrda_fleet.lane_graph import LaneGraph
from nrda_fleet.sim2d import Sim2D
from nrda_fleet.tasks import Task,generate_workload
from nrda_fleet.metrics import FleetLedger
evidence=pathlib.Path(__file__).resolve().parent; label=sys.argv[1]
out=pathlib.Path(sys.argv[2]); out.mkdir(parents=True,exist_ok=False)
s=Site.load(); g=LaneGraph.load_or_build(s)
sim=Sim2D(s,g,AgentConfig(latency=.1),robots=20,seed=1,lidar=True,beams=91,latency=.1,floor_boxes=True)
tasks={t.task_id:t for t in generate_workload({n:a.station for n,a in g.stations.items()},60,6.,1,t0=15.)}
for t in json.load(open(evidence/'tasks.json')):
 tasks[t['task_id']]=Task(**{k:t[k] for k in ('task_id','pickup','dropoff','priority','release','deadline','assign_to')})
sim.add_tasks(list(tasks.values())); ledger=FleetLedger(); sim.bus.observers.append(lambda m:ledger.on_message(m,sim.t))
start=time.monotonic(); last=-20.; f=open(out/(label+'_replay.jsonl'),'w',buffering=1)
def record(a):
 global last
 if a.t-last<20:return
 last=a.t
 row={'t':a.t,'completed':sum(e.status=='completed' for e in a.task_events),'collisions':sum(e.level=='COLLISION' for e in a.events),'robots':{rid:{'pose':[r.x,r.y,r.th],'mode':r.agent.mode,'wait':r.agent.waiting_for,'events':list(r.agent.events)[-5:]} for rid,r in a.robots.items()}}
 f.write(json.dumps(row)+'\n'); print(label,round(a.t,1),row['completed'],row['collisions'],flush=True)
sim.run(600,callback=record)
for e in sim.events:ledger.add_safety(e)
json.dump({'kpi':ledger.kpis(),'wall_s':time.monotonic()-start,'events':[e.__dict__ for e in sim.events],'alerts':[a.__dict__ for a in sim.alerts if a.kind.startswith('drp')]},open(out/(label+'_result.json'),'w'),indent=2)
print('DONE',label,ledger.kpis(),flush=True)
