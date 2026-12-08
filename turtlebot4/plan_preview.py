#!/usr/bin/env python3
"""Nav2 global map-frame path preview. Never publishes velocity or motion goal."""
import argparse,json,math,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy,qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer,TransformListener
from nav_msgs.msg import OccupancyGrid,Odometry
from sensor_msgs.msg import LaserScan,BatteryState
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
import numpy as np
from run_context import verified_cache
p=argparse.ArgumentParser();p.add_argument('--score',type=Path,required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--visited',type=Path,required=True);p.add_argument('--blocked',type=Path,required=True);p.add_argument('--bootstrap-candidates',type=Path);p.add_argument('--force-bootstrap',action='store_true');a=p.parse_args()
score=json.loads(a.score.read_text());candidate=score['selected_goal']
bootstrap=a.bootstrap_candidates is not None
if bootstrap:
 from native_real.bootstrap import eligible
 if not eligible(score) and not a.force_bootstrap:raise SystemExit('bootstrap trigger invalid')
 boot_rows=json.loads(a.bootstrap_candidates.read_text())
 candidate=boot_rows[0] if boot_rows else None
else:boot_rows=[]

blocked=json.loads(a.blocked.read_text()) if a.blocked.exists() else []
visited=json.loads(a.visited.read_text()) if a.visited.exists() else []
report={'scope':'entire_live_map','run_id':score.get('run_id'),'map_publisher_gid':score.get('map_publisher_gid'),'robot':score['robot'],'algorithm':score.get('method','mapex'),'motion_enabled':False,'mode':'bootstrap' if bootstrap else 'native','route_valid':False,'mapex_goal':candidate}
def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
rclpy.init();n=Node('fleet_mapex_plan_preview');buf=Buffer();listener=TransformListener(buf,n)
latest={};seen={}
def receiver(k):
 def callback(m):latest[k]=m;seen[k]=time.monotonic()
 return callback
def receive_map(m):
 endpoints=n.get_publishers_info_by_topic('/map')
 if len(endpoints)==1 and list(endpoints[0].endpoint_gid)==score.get('map_publisher_gid'):
  latest['/map']=m;seen['/map']=time.monotonic()
latched=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
subs=[n.create_subscription(c,k,receiver(k),qos_profile_sensor_data) for k,c in [('/scan',LaserScan),('/odom',Odometry),('/battery_state',BatteryState)]]
subs.append(n.create_subscription(OccupancyGrid,'/map',receive_map,latched))
client=ActionClient(n,ComputePathToPose,'/compute_path_to_pose')
def spin_until(pred,seconds):
 end=time.monotonic()+seconds
 while time.monotonic()<end:
  rclpy.spin_once(n,timeout_sec=.1)
  if pred():return True
 return False
def transform():
 try:return buf.lookup_transform('map','base_link',Time())
 except Exception:return None
def run():
 if not candidate:return 'no_frontier'
 if score.get('prediction_source')!='shared_exploration' or not 0<=time.time()-score.get('snapshot_unix_s',0)<=90:return 'score_stale_or_invalid'
 def current_map():
  return ('/map' in latest and latest['/map'].header.frame_id=='map'
          and Time.from_msg(latest['/map'].header.stamp).nanoseconds>=score['map_stamp_ns']
          and time.monotonic()-seen['/map']<5)
 cache=verified_cache()
 if score['run_id']!=cache['run_id'] or score['map_publisher_gid']!=cache['publisher_gid']:return 'score_stale_or_invalid'
 if not spin_until(lambda: current_map() and all(k in latest for k in ('/scan','/odom','/battery_state')) and transform() is not None and client.server_is_ready(),45):return 'live_data_or_planner_missing'
 m=latest['/map'];pose=transform();o=m.info.origin;res=m.info.resolution;w,h=m.info.width,m.info.height
 grid=np.asarray(m.data,dtype=np.int16).reshape(h,w)
 angle=yaw(o.orientation);ca,sa=math.cos(angle),math.sin(angle)
 def cell(x,y):
  dx=x-o.position.x;dy=y-o.position.y
  return math.floor((ca*dx+sa*dy)/res),math.floor((-sa*dx+ca*dy)/res)
 def xy(c,r):
  u=(c+.5)*res;v=(r+.5)*res
  return o.position.x+ca*u-sa*v,o.position.y+sa*u+ca*v
 sx,sy=pose.transform.translation.x,pose.transform.translation.y
 # Verify original scan timestamp is transformable in both costmap frames.
 from rclpy.time import Time as RosTime
 def scan_tf_ok():
  scan=latest['/scan'];stamp=RosTime.from_msg(scan.header.stamp)
  return (time.monotonic()-seen['/scan']<.8 and
          buf.can_transform('odom',scan.header.frame_id,stamp) and
          buf.can_transform('map',scan.header.frame_id,stamp))
 if not spin_until(scan_tf_ok,12):return 'scan_tf_unavailable'

 if not all(map(math.isfinite,(sx,sy))):return 'invalid_pose'
 if math.dist([sx,sy],score['live_pose_xy_m'])>.10:return 'pose_moved_since_scoring'
 report.update({'map_dimensions':[w,h],'map_resolution':res,'start_xy':[sx,sy],'battery_fraction':float(latest['/battery_state'].percentage),'map_age_s':round(time.monotonic()-seen['/map'],3)})
 # Candidate centre may be too near unknown. Try known-free footprint centres nearby,
 # preserving MapEx frontier identity; no predicted free cells are traversable.
 radius=.28 if bootstrap else .23;cells=math.ceil(radius/res);disk=[(i,j) for i in range(-cells,cells+1) for j in range(-cells,cells+1) if math.hypot(i,j)*res<=radius]
 def clear(x,y):
  c,r=cell(x,y)
  return all(0<=c+i<w and 0<=r+j<h and 0<=grid[r+j,c+i]<=25 for i,j in disk)
 _ur=math.ceil(.30/res);_udisk=[(i,j) for i in range(-_ur,_ur+1) for j in range(-_ur,_ur+1) if math.hypot(i,j)*res<.30]
 _orad=.32 if bootstrap else .35;_or=math.ceil(_orad/res);_odisk=[(i,j) for i in range(-_or,_or+1) for j in range(-_or,_or+1) if math.hypot(i,j)*res<_orad]
 def far_occupied(x,y):
  c,r=cell(x,y)
  return all(not(0<=c+i<w and 0<=r+j<h) or grid[r+j,c+i]<=25 for i,j in _odisk)
 def far_unknown(x,y):
  c,r=cell(x,y)
  return all(0<=c+i<w and 0<=r+j<h and grid[r+j,c+i]>=0 for i,j in _udisk)
 _sr=math.ceil(.18/res);_sdisk=[(i,j) for i in range(-_sr,_sr+1) for j in range(-_sr,_sr+1) if math.hypot(i,j)*res<.18]
 def reach_frontier(x,y,gx,gy):
  L=math.hypot(gx-x,gy-y);span=L-.20
  if span<=0:return True
  steps=max(1,math.ceil(span/.025))
  for k in range(steps+1):
   t=span*k/steps/L;c,r=cell(x+(gx-x)*t,y+(gy-y)*t)
   if any(0<=c+i<w and 0<=r+j<h and grid[r+j,c+i]>25 for i,j in _sdisk):return False
  return True
 # Keep original MapEx scores; select highest-ranked safely reachable frontier.
 report['lock_event']=score.get('lock_event');report['ranked_mapex_goal']=candidate;report['frontier_checks']=[];report['attempts']=[]
 for rank,fc in enumerate((boot_rows if bootstrap else sorted(score.get('candidate_scores',[]),key=lambda v:-v['score'])),1):
  gx,gy=fc['x'],fc['y'];c,r=cell(gx,gy);extent=math.ceil(1.2/res);opts=[]
  if not bootstrap and not fc.get('native_valid',False):
   report['frontier_checks'].append({'rank':rank,'candidate_id':fc['candidate_id'],'skip':'native_invalid_or_within_1m'});continue
  if not bootstrap and any(math.dist([gx,gy],v)<.6 for v in blocked):
   report['frontier_checks'].append({'rank':rank,'candidate_id':fc['candidate_id'],'skip':'blocked_after_failed_motion'});continue
  if (.18<=math.hypot(gx-sx,gy-sy)<=.80 if bootstrap else .12<=math.hypot(gx-sx,gy-sy)<float('inf')) and clear(gx,gy) and far_occupied(gx,gy) and (bootstrap or far_unknown(gx,gy)):opts.append((0.,gx,gy))
  for j in (range(0) if bootstrap else range(-extent,extent+1)):
   for i in range(-extent,extent+1):
    x,y=xy(c+i,r+j);delta=math.hypot(x-gx,y-gy);dist=math.hypot(x-sx,y-sy)
    if delta<=1.2 and .12<=dist<float('inf') and clear(x,y) and far_occupied(x,y) and far_unknown(x,y) and reach_frontier(x,y,gx,gy):opts.append((delta,x,y))
  opts=[v for v in opts if not any(math.dist(v[1:],u)<.25 for u in visited)];opts.sort();report['frontier_checks'].append({'rank':rank,'candidate_id':fc['candidate_id'],'options':len(opts)})
  chosen=[]
  for delta,x,y in opts:
   if any(math.hypot(x-u,y-v)<.40 for _,u,v in chosen):continue  # CLAUDE p13: spread endpoints
   chosen.append((delta,x,y))
  # Try spatially diverse endpoints first, then every remaining safe endpoint.
  chosen=chosen[:10]  # CLAUDE p13: at most 10 Nav2 path attempts per frontier
  for delta,x,y in chosen:
   if max(time.monotonic()-seen[k] for k in ('/scan','/odom'))>1:return 'stale_sensor'
   req=ComputePathToPose.Goal();req.goal=PoseStamped();req.goal.header.frame_id='map'  # CLAUDE: stamp 0 = latest TF
   req.goal.pose.position.x=x;req.goal.pose.position.y=y;req.goal.pose.orientation=pose.transform.rotation;req.planner_id='GridBased';req.use_start=False
   f=client.send_goal_async(req)
   if not spin_until(f.done,18):return 'plan_accept_timeout'
   gh=f.result()
   if not gh or not gh.accepted:return 'plan_goal_rejected'
   f=gh.get_result_async()
   if not spin_until(f.done,18):
    gh.cancel_goal_async();return 'plan_result_timeout'
   ans=f.result();pts=ans.result.path.poses if ans else []
   length=sum(math.hypot(u.pose.position.x-v.pose.position.x,u.pose.position.y-v.pose.position.y) for u,v in zip(pts,pts[1:]))
   err=math.hypot(pts[-1].pose.position.x-x,pts[-1].pose.position.y-y) if pts else None
   attempt={'rank':rank,'candidate_id':fc['candidate_id'],'goal_xy':[x,y],'frontier_offset_m':round(delta,3),'status':int(ans.status) if ans else None,'path_points':len(pts),'path_length_m':round(length,3),'endpoint_error_m':round(err,3) if err is not None else None}
   report['attempts'].append(attempt)
   boot_safe=True
   if bootstrap:
    boot_safe=bool(pts) and .12<=length<=1.0 and all(clear(v.pose.position.x,v.pose.position.y) for v in pts)
    if boot_safe:
     for u,v in zip(pts,pts[1:]):
      ux,uy=u.pose.position.x,u.pose.position.y;vx,vy=v.pose.position.x,v.pose.position.y
      steps=max(1,math.ceil(math.hypot(vx-ux,vy-uy)/.025))
      if not all(clear(ux+(vx-ux)*i/steps,uy+(vy-uy)*i/steps) for i in range(steps+1)):
       boot_safe=False;break
    attempt['bootstrap_safe_corridor']=boot_safe
   if boot_safe and ans and ans.status==4 and len(pts)>=2 and err<=.08 and ans.result.path.header.frame_id=='map' and all(math.isfinite(v.pose.position.x) and math.isfinite(v.pose.position.y) and 0<=cell(v.pose.position.x,v.pose.position.y)[0]<w and 0<=cell(v.pose.position.x,v.pose.position.y)[1]<h for v in pts):
    if bootstrap:
     # End with a heading along the path rather than a blind reverse.
     end=pts[-1].pose;prev=pts[-2].pose;heading=math.atan2(end.position.y-prev.position.y,end.position.x-prev.position.x)
     end.orientation.x=0.;end.orientation.y=0.;end.orientation.z=math.sin(heading/2);end.orientation.w=math.cos(heading/2)
    report.update({'route_valid':True,'mapex_goal':fc,'selected_frontier_rank':rank,'safe_goal_options':len(opts),'navigation_goal':attempt,'path_frame':ans.result.path.header.frame_id,'planned_unix_s':time.time(),'path_poses':[[p.pose.position.x,p.pose.position.y,p.pose.orientation.x,p.pose.orientation.y,p.pose.orientation.z,p.pose.orientation.w] for p in pts]})
    return 'plan_preview_complete'
 return 'no_safely_reachable_ranked_frontier'
try:report['status']=run()
finally:
 a.out.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n');print(json.dumps(report,indent=2),flush=True);n.destroy_node();rclpy.shutdown()
