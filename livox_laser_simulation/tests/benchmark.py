"""Wall-clock benchmark for an original build and the current query modes.
Source ROS and the current workspace, then pass --baseline-lib /path/to/original/lib.
Requires local ROS/Gazebo ports 11329/11349 and writes results/logs under /tmp.
The fixture is deliberately small; these numbers do not predict large-scene speedups.
"""
import argparse
import json
import os
from pathlib import Path
import re
import signal
import statistics
import subprocess
import tempfile
import time
import xml.etree.ElementTree as E

parser=argparse.ArgumentParser()
parser.add_argument('--baseline-lib')
parser.add_argument('--scenario')
parser.add_argument('--seconds',type=float,default=8)
args=parser.parse_args()
root=Path(__file__).resolve().parent
current=os.environ.get('GAZEBO_PLUGIN_PATH','')
os.environ.update(ROS_MASTER_URI='http://127.0.0.1:11329',ROS_HOME='/tmp/mid360-ros',ROS_LOG_DIR='/tmp/mid360-ros/log',GAZEBO_MASTER_URI='http://127.0.0.1:11349',GAZEBO_MODEL_DATABASE_URI='')
processes=[]
def start(cmd,log,env=None):
    with open(log,'w') as output:
        p=subprocess.Popen(cmd,stdout=output,stderr=subprocess.STDOUT,start_new_session=True,env=env)
    processes.append(p)
    return p

def stop(p):
    if p.poll() is None: os.killpg(p.pid,signal.SIGINT)
    try: p.wait(timeout=15)
    except subprocess.TimeoutExpired:
        with open('/tmp/mid360-shutdown-stack.log','w') as trace:
            subprocess.run(['gdb','--batch','-p',str(p.pid),'-ex','thread apply all bt','-ex','detach'],stdout=trace,stderr=subprocess.STDOUT,timeout=10)
        os.killpg(p.pid,signal.SIGKILL); p.wait()
        raise RuntimeError('forced shutdown')
    if p.returncode not in (0,-signal.SIGINT): raise RuntimeError(('process exit',p.returncode))

results={}
try:
    master=start(['roscore','-p','11329'],'/tmp/mid360-benchmark-master.log')
    time.sleep(3)
    import rospy
    from sensor_msgs.msg import PointCloud2
    rospy.init_node('mid360_benchmark',disable_signals=True)
    rospy.set_param('/use_sim_time',True)
    scenarios=[]
    if args.baseline_lib: scenarios.append(('original',args.baseline_lib,False,1))
    scenarios += [('serial-query',None,False,4),('private-1',None,True,1),('private-4',None,True,4)]
    for name,library,parallel,workers in scenarios:
        if args.scenario and args.scenario != name: continue
        world=E.parse(root/'query_validation.world')
        w=world.getroot().find('world')
        for model in list(w.findall('model')):
            if model.get('name','').startswith('lidar') and model.get('name')!='lidar2': w.remove(model)
        for uri in world.findall('.//mesh/uri'): uri.text=(root/'query_room.stl').as_uri()
        physics=w.find('physics')
        E.SubElement(physics,'real_time_update_rate').text='0'
        sensor=world.find('.//sensor')
        sensor.find('update_rate').text='1000'
        plugin=sensor.find('plugin')
        plugin.find('samples').text='20000'; plugin.find('downsample').text='1'
        plugin.find('validate_queries').text='false'
        E.SubElement(plugin,'parallel_queries').text=str(parallel).lower()
        E.SubElement(plugin,'worker_threads').text=str(workers)
        path='/tmp/mid360-benchmark-'+name+'.world'
        world.write(path)
        env=os.environ.copy()
        env['GAZEBO_PLUGIN_PATH']=(library+':' if library else '')+current+':/usr/lib/x86_64-linux-gnu/gazebo-11/plugins'
        log='/tmp/mid360-benchmark-'+name+'.log'
        samples=[]
        sub=rospy.Subscriber('/test/cloud2',PointCloud2,lambda m:samples.append((time.monotonic(),m.header.stamp.to_sec(),m.header.seq,m.width*m.height)),queue_size=10)
        server=start(['gzserver','-s','libgazebo_ros_api_plugin.so',path],log,env)
        deadline=time.monotonic()+30
        while not samples and time.monotonic()<deadline:
            if server.poll() is not None: raise RuntimeError('server exited during loading')
            time.sleep(.05)
        if not samples: raise RuntimeError('no cloud received')
        time.sleep(1)
        samples.clear()
        time.sleep(args.seconds)
        sub.unregister()
        stop(server)
        if len(samples)<5: raise RuntimeError('insufficient benchmark frames')
        wall=samples[-1][0]-samples[0][0]
        gaps=sum(max(0,b[2]-a[2]-1) for a,b in zip(samples,samples[1:]))
        result={'frames':len(samples),'receive_hz':(len(samples)-1)/wall,
                'simulation_time_per_wall_second':(samples[-1][1]-samples[0][1])/wall,
                'sequence_gaps':gaps,'points':samples[-1][3]}
        text=Path(log).read_text()
        rows=re.findall(r'lock_wait=([\d.e+-]+) lock_hold=([\d.e+-]+) private_query=([\d.e+-]+)',text)
        if rows:
            values=[tuple(map(float,r)) for r in rows[1:]] or [tuple(map(float,rows[0]))]
            for i,field in enumerate(['lock_wait_ms','lock_hold_ms','private_query_ms']):
                result[field]=statistics.median(v[i] for v in values)
        assert 'uses serial ODE' not in text
        results[name]=result
        print(name,json.dumps(result),flush=True)
finally:
    errors=[]
    for p in reversed(processes):
        try: stop(p)
        except Exception as e: errors.append(str(e))
    Path('/tmp/mid360-benchmark-results.json').write_text(json.dumps(results,indent=2))
    if errors: raise RuntimeError(errors)
