import json,ast,math,sys,pathlib
from nrda_fleet.agent import AgentConfig
from nrda_fleet.site import Site
from nrda_fleet.lane_graph import LaneGraph
from nrda_fleet.sim2d import Sim2D
from nrda_fleet.trajectory import Leg
out=pathlib.Path(__file__).resolve().parent; label=sys.argv[1]
if (out/(label+'_pair.json')).exists(): raise FileExistsError('Choose a new label to preserve existing evidence')
row=json.load(open(out/'captured_fleet_301_2.json'))
captured={a['id']:a for a in row['fleet'] if a['id'] in ('AMR_11','AMR_17')}
s=Site.load();s.robots={rid:s.robots[rid] for rid in captured};g=LaneGraph.load_or_build(s)
sim=Sim2D(s,g,AgentConfig(latency=.1),seed=1,beams=271,latency=.1,floor_boxes=True);sim.t=301.2
for rid,r in sim.robots.items():
 p=captured[rid]; r.x,r.y,r.th=p['x'],p['y'],p['th'];a=r.agent
 a.pose=(r.x,r.y,r.th);a.station=None;a.t=sim.t;a.v=a.w=0.
 call=ast.parse(p['control']['values']['first_leg'],mode='eval').body
 a.legs=[Leg(**{kw.arg:ast.literal_eval(kw.value) for kw in call.keywords})];a._leg_start=(r.x,r.y)
 assert a._go(p['goal'],p['mode'])
last=sim.t-5;rows=[]
def record(ss):
 global last
 if ss.t-last<5:return
 last=ss.t
 rows.append({'t':ss.t,'robots':{rid:{'pose':[r.x,r.y,r.th],'mode':r.agent.mode,'wait':r.agent.waiting_for,'events':list(r.agent.events)[-8:]} for rid,r in ss.robots.items()}})
sim.run(90,callback=record)
res={'collisions':[e.__dict__ for e in sim.events if e.level=='COLLISION'],'robots':{rid:{'displacement':math.hypot(r.x-captured[rid]['x'],r.y-captured[rid]['y']),'pose':[r.x,r.y,r.th],'mode':r.agent.mode,'events':list(r.agent.events)} for rid,r in sim.robots.items()},'rows':rows}
json.dump(res,open(out/(label+'_pair.json'),'w'),indent=2); print(label,'collisions',len(res['collisions']))
for rid,r in res['robots'].items(): print(rid,'distance',r['displacement'],'mode',r['mode'],'events',r['events'][-8:])
