#!/usr/bin/env python3
"""Read-only Gazebo truth observer; never publishes control or localization."""
import argparse
import json
import math
from pathlib import Path
import yaml


def rectangle(x,y,yaw,hx,hy):
    c,s=math.cos(yaw),math.sin(yaw)
    return [(x+c*a-s*b,y+s*a+c*b) for a,b in ((hx,hy),(-hx,hy),(-hx,-hy),(hx,-hy))]


def separation(a,b):
    """Euclidean polygon separation, zero for overlap (independent of costmaps)."""
    edges=lambda p:list(zip(p,p[1:]+p[:1]))
    disjoint=False
    for polygon in (a,b):
        for p,q in edges(polygon):
            axis=(p[1]-q[1],q[0]-p[0])
            project=lambda vertices:[v[0]*axis[0]+v[1]*axis[1] for v in vertices]
            u,v=project(a),project(b)
            disjoint |= max(u)<min(v) or max(v)<min(u)
    if not disjoint:return 0.
    def distance(p,x,y):
        dx,dy=y[0]-x[0],y[1]-x[1]
        t=max(0.,min(1.,((p[0]-x[0])*dx+(p[1]-x[1])*dy)/(dx*dx+dy*dy)))
        return math.hypot(p[0]-x[0]-t*dx,p[1]-x[1]-t*dy)
    return min(distance(p,x,y) for vertices,polygon in ((a,b),(b,a))
               for p in vertices for x,y in edges(polygon))


def main():
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.qos import qos_profile_sensor_data
    from validate_mapping_scenarios import SCENARIOS
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scenario',choices=SCENARIOS)
    parser.add_argument('--output',required=True)
    args=parser.parse_args()
    out=Path(args.output)
    field=yaml.safe_load((Path(__file__).resolve().parents[1]/
        'ros2_ws/src/jar_gazebo/config/field_config.yaml').read_text())
    goal=[field['robot_spawn'][k] for k in ('x','y','yaw')]
    obstacles=[rectangle(x,y,0.,sx/2,sy/2) for x,y,sx,sy in SCENARIOS[args.scenario]]
    result=dict(samples=0,min_obstacle_clearance_m=None,overlap_samples=0,final_pose=None,
        scope='50 Hz sampled Gazebo truth vs rectangular chassis and injected obstacles; not contact-sensor or real hardware evidence')
    last=-1e9
    def observe(msg):
        nonlocal last
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if stamp-last<.02:return
        last=stamp
        p,q=msg.pose.position,msg.pose.orientation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        result['samples']+=1;result['final_pose']=[p.x,p.y,yaw]
        body=rectangle(p.x,p.y,yaw,.1425,.128)
        if obstacles:
            distance=min(separation(body,o) for o in obstacles)
            previous=result['min_obstacle_clearance_m']
            result['min_obstacle_clearance_m']=distance if previous is None else min(previous,distance)
            result['overlap_samples']+=int(distance==0.)
    rclpy.init();node=rclpy.create_node('geometry_observer')
    node.create_subscription(PoseStamped,'/sim_gt_pose',observe,qos_profile_sensor_data)
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if result['final_pose']:
            p=result['final_pose']
            result['return_position_error_m']=math.dist(p[:2],goal[:2])
            result['return_heading_error_rad']=abs(math.atan2(math.sin(p[2]-goal[2]),math.cos(p[2]-goal[2])))
        out.write_text(json.dumps(result,indent=2))
        node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
