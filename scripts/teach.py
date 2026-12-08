"""Record stationary body drafts, manage ordered routes, preview individual stops."""
import argparse,json,time
from pathlib import Path
from waypoint_store import WaypointStore
from view_floor_map import verify_bundle


def main():
    root=Path(__file__).resolve().parents[1]
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map',type=Path,default=root/'data/maps/room_20261126_v2')
    sub=parser.add_subparsers(dest='command',required=True)
    record=sub.add_parser('record');record.add_argument('--name',default='');record.add_argument('--draft',action='store_true')
    record.add_argument('--replace',type=int);record.add_argument('--position-tolerance',type=float,default=.20)
    record.add_argument('--yaw-tolerance-deg',type=float,default=10.)
    sub.add_parser('list');delete=sub.add_parser('delete');delete.add_argument('point_id',type=int)
    route=sub.add_parser('route');route.add_argument('name');route.add_argument('point_ids',nargs='+',type=int)
    sub.add_parser('routes')
    preview=sub.add_parser('preview');preview.add_argument('name');preview.add_argument('--index',type=int,default=1,help='1-based route stop index')
    args=parser.parse_args();store=WaypointStore(args.map);verify_bundle(args.map,store.bundle)
    if args.command=='list':result=store.read('points')
    elif args.command=='routes':result=store.read('routes')
    elif args.command=='route':result=store.route(args.name,args.point_ids)
    elif args.command=='delete':store.delete(args.point_id);result={'deleted':args.point_id}
    else:
        import rclpy
        from rclpy.node import Node
        from std_msgs.msg import String
        from geometry_msgs.msg import PoseStamped
        rclpy.init();node=Node('embuddy_teach_cli')
        try:
            if args.command=='record':
                if not args.draft:raise ValueError('Current body poses are unverified; use --draft for draft capture only')
                data={}
                subscription=node.create_subscription(String,'/embuddy/teaching/body_candidate',lambda msg:data.update(json.loads(msg.data)),10)
                start=time.monotonic();print('等待定位有效、头腰固定、机体停稳……',flush=True)
                while time.monotonic()-start<15:
                    rclpy.spin_once(node,timeout_sec=.1)
                    if data.get('capture_ready'):break
                if not data.get('capture_ready'):raise ValueError(data.get('reason','Teaching node not running; start navigation_preview.sh'))
                result=store.record(data,args.name,args.draft,args.replace,args.position_tolerance,args.yaw_tolerance_deg)
            else:
                points=store.resolve_route(args.name)
                if not 1<=args.index<=len(points):raise ValueError('Route index out of range')
                point=points[args.index-1]
                publisher=node.create_publisher(PoseStamped,'/embuddy/navigation/preview_goal',10)
                start=time.monotonic()
                while publisher.get_subscription_count()==0 and time.monotonic()-start<3:rclpy.spin_once(node,timeout_sec=.1)
                if publisher.get_subscription_count()==0:raise ValueError('Navigation preview is not running')
                import math
                goal=PoseStamped();goal.header.frame_id=store.bundle['frame_id'];goal.header.stamp=node.get_clock().now().to_msg()
                goal.pose.position.x=point['x'];goal.pose.position.y=point['y'];goal.pose.orientation.z=math.sin(point['yaw']/2);goal.pose.orientation.w=math.cos(point['yaw']/2)
                for _ in range(3):publisher.publish(goal);rclpy.spin_once(node,timeout_sec=.1)
                result={'route':args.name,'stop_index':args.index,'point':point,'preview_only':True,'motion_commands':False}
        finally:node.destroy_node();rclpy.shutdown()
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':
    try:main()
    except (ValueError,OSError,KeyError) as error:raise SystemExit('错误：'+str(error))
