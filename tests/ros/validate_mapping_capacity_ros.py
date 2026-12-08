"""Real saved 121s bag on isolated domain79. No live sensor or actuation use."""
import argparse,json,os,signal,subprocess,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy,QoSProfile,ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger


def main():
    assert os.environ.get('ROS_DOMAIN_ID')=='79' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
    assert not os.environ.get('CYCLONEDDS_URI')
    p=argparse.ArgumentParser();p.add_argument('source');p.add_argument('--output',required=True);a=p.parse_args()
    source=Path(a.source);out=Path(a.output);out.mkdir(parents=True,exist_ok=False)
    cfg=json.loads((source/'session.json').read_text())['config'];prefix=cfg['topic_prefix']
    root=Path(__file__).resolve().parents[2]
    rclpy.init();node=Node('capacity_regression_test');status={};history=[];children=[];handles=[]
    def receive(m):
        status.update(json.loads(m.data));history.append({'at':time.monotonic(),**status})
    qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    sub=node.create_subscription(String,'/embuddy/mapping/status',receive,qos)
    clients={k:node.create_client(Trigger,'/embuddy/mapping/'+k) for k in ('start','stop')}
    def spin_until(pred,timeout):
        end=time.monotonic()+timeout
        while not pred() and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
        assert pred(),status
    def launch(cmd,name):
        f=(out/name).open('w');handles.append(f)
        process=subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT,start_new_session=True);children.append(process);return process
    def call(k):
        assert clients[k].wait_for_service(timeout_sec=12)
        f=clients[k].call_async(Trigger.Request());spin_until(f.done,100 if k=='stop' else 15)
        assert f.result().success,f.result().message
    try:
        app=launch(['python3',str(root/'src/embuddy_mapping/embuddy_mapping/mapping_session.py'),'--ros-args',
                    '-p','topic_prefix:=/capacity_replay','-p','expected_frame:='+cfg['expected_frame'],
                    '-p','record_bag:=false','-p','checkpoint_sec:=3.0','-p','cache_mb:=32',
                    '-p','output_root:='+str(out/'sessions')],'node.log')
        spin_until(lambda:bool(status),15)
        player=launch(['ros2','bag','play',str(source/'raw_bag'),'--delay','1','--rate','1',
                       '--topics',prefix+'/cloud/slam',prefix+'/odometry','--remap',
                       prefix+'/cloud/slam:=/capacity_replay/cloud/slam',prefix+'/odometry:=/capacity_replay/odometry'],'player.log')
        spin_until(lambda:status.get('state')=='READY',20);call('start')
        reported=0;deadline=time.monotonic()+160
        while player.poll() is None and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
            assert status.get('state')!='ERROR',status
            assert app.poll() is None,(out/'node.log').read_text()
            if time.monotonic()-reported>15:
                print(json.dumps({k:status.get(k) for k in ('state','frames','voxels','elapsed_sec','storage')}),flush=True);reported=time.monotonic()
        assert player.poll()==0,'Replay timeout/failure'
        call('stop');spin_until(lambda:status.get('state')=='STOPPED',10)
        manifest=json.loads((Path(status['session_dir'])/'session.json').read_text())
        assert manifest['voxels']>1000000,manifest
        assert manifest['capacity_drops']==0 and not manifest['odometry_events'],manifest
        assert manifest['storage']['pending_frames']==0 and manifest['storage']['checkpoints']>=2
        data=(Path(status['session_dir'])/'map.pcd').read_bytes();header,payload=data.split(b'DATA binary\n',1)
        points=int(next(x.split()[1] for x in header.splitlines() if x.startswith(b'POINTS ')))
        assert points==manifest['voxels'] and len(payload)==16*points
        gaps=[b['at']-a['at'] for a,b in zip(history,history[1:]) if a['state']=='RECORDING' and b['state']=='RECORDING']
        result={'success':True,'points':points,'frames':manifest['frames'],'elapsed_sec':manifest['elapsed_sec'],
                'checkpoints':manifest['storage']['checkpoints'],'max_status_gap_sec':max(gaps,default=0),
                'odometry_events':manifest['odometry_events'],'session':status['session_dir'],'motion_commands':False}
        (out/'validation.json').write_text(json.dumps(result,indent=2));print(json.dumps(result),flush=True)
    finally:
        for child in reversed(children):
            if child.poll() is None:
                os.killpg(child.pid,signal.SIGINT)
                try:child.wait(timeout=100)
                except subprocess.TimeoutExpired:child.terminate();child.wait(timeout=10)
        for f in handles:f.close()
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
