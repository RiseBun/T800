"""Project a fresh, valid 3D sensor pose onto its matching 2D map for display."""
import json,math,time
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from visualization_msgs.msg import Marker,MarkerArray


def project_pose(bundle,status,status_at,pose,pose_at,now):
    if (not status.get('valid') or status.get('state')!='LOCALIZED' or
            status.get('map_sha256')!=bundle['source_pcd_sha256'] or
            status.get('map_version')!=bundle['map_version'] or
            status.get('map_frame')!=bundle['frame_id'] or
            now-status_at>2 or pose is None or now-pose_at>1.2 or
            pose.header.frame_id!=bundle['frame_id']):
        return None
    stamp=pose.header.stamp.sec*1000000000+pose.header.stamp.nanosec
    if abs(stamp-status.get('sensor_stamp_ns',-10000000000))>1000000000:
        return None
    p,q=pose.pose.position,pose.pose.orientation
    values=[p.x,p.y,q.x,q.y,q.z,q.w]
    if not all(math.isfinite(v) for v in values):return None
    return p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


class LocalizationOverlay:
    def __init__(self,node,bundle):
        self.node,self.bundle=node,bundle
        self.status={};self.pose=None;self.status_at=self.pose_at=0.
        self.last_xy=(2.,-1.)
        self.publisher=node.create_publisher(MarkerArray,'/embuddy/localization/display',10)
        self.status_sub=node.create_subscription(String,'/embuddy/localization/status',self.receive_status,10)
        self.pose_sub=node.create_subscription(PoseStamped,'/embuddy/localization/sensor_pose',self.receive_pose,10)
        self.timer=node.create_timer(.2,self.publish)
    def receive_status(self,msg):
        self.status=json.loads(msg.data);self.status_at=time.monotonic()
    def receive_pose(self,msg):
        self.pose=msg;self.pose_at=time.monotonic()
    def publish(self):
        now=time.monotonic()
        projected=project_pose(self.bundle,self.status,self.status_at,self.pose,self.pose_at,now)
        arrow=Marker();arrow.header.frame_id=self.bundle['frame_id']
        arrow.header.stamp=self.node.get_clock().now().to_msg()
        arrow.ns='odin_sensor_position';arrow.id=0;arrow.type=Marker.ARROW
        arrow.lifetime.sec=1;arrow.lifetime.nanosec=200000000
        arrow.action=Marker.DELETE
        if projected:
            x,y,yaw=projected;self.last_xy=(x,y)
            arrow.action=Marker.ADD
            arrow.pose.position.x=x;arrow.pose.position.y=y;arrow.pose.position.z=.12
            arrow.pose.orientation.z=math.sin(yaw/2);arrow.pose.orientation.w=math.cos(yaw/2)
            arrow.scale.x=.7;arrow.scale.y=.14;arrow.scale.z=.18
            arrow.color.g=.85;arrow.color.r=.1;arrow.color.b=.3;arrow.color.a=1.
        text=Marker();text.header=arrow.header;text.ns=arrow.ns;text.id=1
        text.type=Marker.TEXT_VIEW_FACING;text.action=Marker.ADD;text.lifetime=arrow.lifetime
        text.pose.position.x=self.last_xy[0];text.pose.position.y=self.last_xy[1]+.6
        text.pose.position.z=.2;text.pose.orientation.w=1.;text.scale.z=.25
        text.color.a=1.;text.color.r=.1 if projected else .9;text.color.g=.65 if projected else .15
        state=self.status.get('state','OFFLINE') if now-self.status_at<2 else 'OFFLINE'
        if not projected and state=='LOCALIZED':state='STALE / MAP MISMATCH'
        text.text='Odin sensor: '+state
        self.publisher.publish(MarkerArray(markers=[arrow,text]))
