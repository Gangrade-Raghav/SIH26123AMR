import json,math,sys,pathlib
from nrda_fleet.agent import AgentConfig
from nrda_fleet.site import Site
from nrda_fleet.lane_graph import LaneGraph
from nrda_fleet.sim2d import Sim2D
from nrda_fleet.trajectory import Leg
out=pathlib.Path(__file__).resolve().parent;label=sys.argv[1]
if (out/(label+'_pallet.json')).exists(): raise FileExistsError('Choose a new output label')
s=Site.load();s.robots={'AMR_15':s.robots['AMR_15']};g=LaneGraph.load_or_build(s)
sim=Sim2D(s,g,AgentConfig(latency=.1),seed=1,beams=271,latency=.1,floor_boxes=True);sim.t=170.2
r=sim.robots['AMR_15'];r.x,r.y,r.th=-6.58,-1.99,1.008;a=r.agent;a.pose=(r.x,r.y,r.th);a.station=None;a.t=sim.t
node=g.nearest_node(-6.6,-.8,math.pi/2)
a.legs=[Leg('rotate',th1=math.pi/2),Leg('move',-6.6,-.8,tag=node[0])];a._leg_start=(r.x,r.y)
assert a._go('P04','to_pickup')
a.known_obstacles['lidar:AMR_17:4']=(-12.279173422207016,-1.924003185416396,1.,1.);a._obstacle_seen['lidar:AMR_17:4']=sim.t
rows=[];last=sim.t-5

def rec(s):
 global last
 if s.t-last<5:return
 last=s.t; rows.append({'t':s.t,'pose':[r.x,r.y,r.th],'mode':a.mode,'wait':a.waiting_for,'events':list(a.events)[-6:]})
sim.run(120,callback=rec)
res={'collisions':[e.__dict__ for e in sim.events if e.level=='COLLISION'],'pose':[r.x,r.y,r.th],'mode':a.mode,'events':list(a.events),'rows':rows}
json.dump(res,open(out/(label+'_pallet.json'),'w'),indent=2);print(label,'collisions',len(res['collisions']),'pose',res['pose'],'mode',a.mode,'events',list(a.events)[-12:])
