"""Run after sourcing ROS and this package devel space; requires gzserver/gazebo_ros.
Checks all output formats in a static scene, timestamp order and graceful shutdown.
This is a smoke test, not proof of ODE query equivalence or performance.
"""
import os, subprocess, time, signal
from pathlib import Path
os.environ.update(ROS_MASTER_URI='http://127.0.0.1:11329', ROS_HOME='/tmp/mid360-ros', ROS_LOG_DIR='/tmp/mid360-ros/log', GAZEBO_MASTER_URI='http://127.0.0.1:11349', GAZEBO_LOG_PATH='/tmp/mid360-gazebo', GAZEBO_MODEL_DATABASE_URI='', GAZEBO_PLUGIN_PATH=os.environ.get('GAZEBO_PLUGIN_PATH','')+':/usr/lib/x86_64-linux-gnu/gazebo-11/plugins')
test_world=os.environ.get('MID360_TEST_WORLD',str(Path(__file__).with_name('pipeline_smoke.world')))
processes=[]
try:
 for cmd,path in [(['roscore','-p','11329'],'/tmp/mid360-roscore.log'),(['gzserver','--verbose','-s','libgazebo_ros_api_plugin.so',test_world],'/tmp/mid360-gzserver.log')]:
  if cmd[0]=='gzserver' and os.environ.get('MID360_GDB'): cmd=['gdb','--batch','-ex','handle SIGINT nostop noprint pass','-ex','run','-ex','thread apply all bt','--args']+cmd
  f=open(path,'w'); processes.append(subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)); time.sleep(3)
 import rospy
 from sensor_msgs import point_cloud2
 from sensor_msgs.msg import PointCloud, PointCloud2
 from livox_laser_simulation.msg import CustomMsg
 rospy.init_node('pipeline_check',disable_signals=True)
 seen=[[] for _ in range(4)]
 def receive(msg,mode): seen[mode].append(msg)
 subscribers=[rospy.Subscriber('/test/cloud'+str(i), cls, receive, callback_args=i,queue_size=30) for i,cls in enumerate([PointCloud,PointCloud2,PointCloud2,CustomMsg])]
 deadline=time.monotonic()+35
 while time.monotonic()<deadline and min(map(len,seen))<5:
  if any(p.poll() is not None for p in processes): raise RuntimeError('server exited')
  time.sleep(.1)
 for mode,messages in enumerate(seen):
  assert len(messages)>=5,(mode,len(messages))
  stamps=[m.header.stamp.to_nsec() for m in messages]
  assert all(b>a for a,b in zip(stamps,stamps[1:])),stamps
  for m in messages:
   count=m.width*m.height if mode in (1,2) else len(m.points)
   expected=(3 if m.header.seq%2 else 4) if os.environ.get('MID360_FILTER_PATTERN') else 2000
   assert count==expected,(mode,count,expected,m.header.seq)
   assert m.header.frame_id=='base_link'
   if mode==3:
    assert m.timebase==m.header.stamp.to_nsec()
    assert m.point_num==expected
    stride=10000 if os.environ.get('MID360_FILTER_PATTERN') else 5000*int(os.environ.get('MID360_DOWNSAMPLE','1'))
    first_offset=5000*(m.header.seq%2) if os.environ.get('MID360_FILTER_PATTERN') else 0
    assert m.points[0].offset_time==first_offset
    assert m.points[1].offset_time-m.points[0].offset_time==stride
  print('mode',mode,'messages',len(messages),'points',count,'monotonic sample timestamps',flush=True)

 # All sensors use the same scan pattern and pose. Match source sequence, then
 # compare coordinates across legacy, XYZ, Livox and CustomMsg representations.
 maps=[{m.header.seq:m for m in messages} for messages in seen]
 common=set(maps[0]).intersection(*[set(m) for m in maps[1:]])
 assert common,'no common scan sequence'
 for sequence in sorted(common):
  messages=[m[sequence] for m in maps]
  coordinates=[[(p.x,p.y,p.z) for p in messages[0].points],
    list(point_cloud2.read_points(messages[1],field_names=('x','y','z'),skip_nans=False)),
    list(point_cloud2.read_points(messages[2],field_names=('x','y','z'),skip_nans=False)),
    [(p.x,p.y,p.z) for p in messages[3].points]]
  for points in coordinates[1:]:
   assert len(points)==len(coordinates[0])
   assert all(abs(a-b)<=1e-5 for pa,pb in zip(points,coordinates[0]) for a,b in zip(pa,pb)),sequence
  if os.environ.get('MID360_FAR_GEOMETRY'):
   assert all(v==0 for p in coordinates[2] for v in p)
   assert all(p[0]==23 for p in point_cloud2.read_points(messages[2],field_names=('intensity',)))
  livox=list(point_cloud2.read_points(messages[2],field_names=('tag','line','timestamp'),skip_nans=False))
  stride=10000 if os.environ.get('MID360_FILTER_PATTERN') else 5000*int(os.environ.get('MID360_DOWNSAMPLE','1'))
  first_offset=5000*(sequence%2) if os.environ.get('MID360_FILTER_PATTERN') else 0
  for i,(tag,line,timestamp) in enumerate(livox):
   assert abs(timestamp-(messages[2].header.stamp.to_nsec()+first_offset+i*stride))<1
   assert tag==0 and line==messages[3].points[i].line
 print('coordinate/order equivalence across all four output modes passed',flush=True)
 if os.environ.get('MID360_VALIDATE_DYNAMIC'):
  from gazebo_msgs.srv import SetModelState, DeleteModel, SpawnModel
  from gazebo_msgs.msg import ModelState
  from geometry_msgs.msg import Pose
  from sensor_msgs import point_cloud2
  from std_srvs.srv import Empty
  topics=subprocess.check_output(['gz','topic','-l'],text=True,timeout=10)
  topic=next(line.strip() for line in topics.splitlines() if 'lidar2' in line and line.strip().endswith('/scan'))
  with open('/tmp/mid360-visual-scan.log','w') as visual:
   client=subprocess.Popen(['gz','topic','-e',topic],stdout=visual,stderr=subprocess.STDOUT,start_new_session=True)
   try:
    deadline=time.monotonic()+12
    while time.monotonic()<deadline and 'vertical_count: 50' not in Path('/tmp/mid360-visual-scan.log').read_text():
     time.sleep(.1)
   finally:
    if client.poll() is None: os.killpg(client.pid,signal.SIGINT)
    client.wait(timeout=5)
  visual=Path('/tmp/mid360-visual-scan.log').read_text()
  assert 'vertical_count: 50' in visual and visual.count('ranges:')>=5000,visual[:500]
  print('visualization grid publication passed',flush=True)
  def tick():
   before=[len(m) for m in seen]
   deadline=time.monotonic()+15
   while time.monotonic()<deadline and any(len(m)<n+3 for m,n in zip(seen,before)):
    if any(p.poll() is not None for p in processes): raise RuntimeError('server exited')
    time.sleep(.1)
   assert all(len(m)>=n+3 for m,n in zip(seen,before)),list(map(len,seen))
  def move(name,x,y,z):
   state=ModelState(model_name=name)
   state.pose.position.x=x; state.pose.position.y=y; state.pose.position.z=z
   state.pose.orientation.w=1
   # This ROS service changes poses without taking Gazebo's physics mutex.
   # Pause and drain in-flight scans around teleports; ordinary physics motion
   # remains active during the subsequent reference comparisons.
   rospy.ServiceProxy('/gazebo/pause_physics',Empty)()
   time.sleep(.1)
   if name=='sphere': state.twist.linear.x=.2
   assert rospy.ServiceProxy('/gazebo/set_model_state',SetModelState)(state).success
   rospy.ServiceProxy('/gazebo/unpause_physics',Empty)()
   tick()
  move('room',0,0,1)
  move('sphere',2,0,2)
  xml='<sdf version="1.6"><model name="inserted"><static>true</static><link name="link"><collision name="c"><laser_retro>91</laser_retro><geometry><box><size>2 2 2</size></box></geometry></collision></link></model></sdf>'
  pose=Pose(); pose.position.y=2; pose.position.z=2; pose.orientation.w=1
  spawn=rospy.ServiceProxy('/gazebo/spawn_sdf_model',SpawnModel)
  delete=rospy.ServiceProxy('/gazebo/delete_model',DeleteModel)
  for _ in range(2):
   assert spawn('inserted',xml,'',pose,'world').success
   tick()
   assert delete('inserted').success
   tick()
  rospy.ServiceProxy('/gazebo/pause_physics',Empty)()
  time.sleep(.1)
  rospy.ServiceProxy('/gazebo/reset_world',Empty)()
  rospy.ServiceProxy('/gazebo/unpause_physics',Empty)()
  tick()
  from concurrent.futures import ThreadPoolExecutor
  executor=ThreadPoolExecutor(max_workers=1)
  removal=executor.submit(rospy.ServiceProxy('/gazebo/delete_model',DeleteModel),'lidar3')
  try:
   result=removal.result(timeout=8)
   assert result.success,result.status_message
  finally:
   executor.shutdown(wait=False)
  # Removal while other sensors continue scanning exercises plugin teardown.
  before=len(seen[0]); time.sleep(1)
  assert len(seen[0])>before
  print('dynamic movement, insertion/deletion, world reset and active sensor removal passed',flush=True)

finally:
 failures=[]
 for p in reversed(processes):
  if p.poll() is None: os.killpg(p.pid,signal.SIGINT)
 for p in reversed(processes):
  try:
   p.wait(timeout=15)
   print("process exit",p.args[0],p.returncode,flush=True)
   if p.returncode not in (0,-signal.SIGINT): failures.append((p.args,p.returncode))
  except subprocess.TimeoutExpired:
   os.killpg(p.pid,signal.SIGKILL); p.wait(); failures.append(('forced shutdown',p.args))
 assert not failures,failures
