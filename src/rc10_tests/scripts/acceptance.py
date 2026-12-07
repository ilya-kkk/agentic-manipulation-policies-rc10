#!/usr/bin/env python3
"""Exercise the same MoveIt services and action in either backend."""
import argparse
import json
import math
import time
import os
import subprocess
from visualization_msgs.msg import Marker
from pathlib import Path
from threading import Thread
import numpy as np
import rclpy
from control_msgs.msg import JointTrajectoryControllerState
from geometry_msgs.msg import Pose
from moveit_msgs.msg import DisplayTrajectory
from rc10_examples.client import ARM, RC10, RobotTrajectory, box, deserialize_message


def values(client):
    js = client.get_robot_state().joint_state
    return np.array([js.position[js.name.index(n)] for n in ARM])


def xyz(p):
    return np.array([p.position.x,p.position.y,p.position.z])


def quat(p):
    return np.array([p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w])


def target(q):
    return dict(zip(ARM,map(float,q), strict=True))


def motion(c):
    q = np.zeros(6)
    errors = []
    for i in range(12):
        q[i % 6] = .18 if i < 6 else 0
        c.execute_plan(c.plan_joints(target(q)))
        errors.append(float(max(abs(values(c)-q))))
    assert max(errors) < .01, errors
    return {'movements':len(errors),'max_joint_error_rad':max(errors)}


def kinematics(c):
    rng = np.random.default_rng(42)
    pos, ang = [], []
    for _ in range(20):
        q = rng.uniform(-.45,.45,6)
        pose = c.get_tcp_pose(target(q))
        recovered = c.ik(pose,target(q+rng.normal(0,.04,6)))
        fk = c.get_tcp_pose(recovered).pose
        pos.append(np.linalg.norm(xyz(pose.pose)-xyz(fk)))
        ang.append(2*math.acos(min(1.,abs(quat(pose.pose)@quat(fk)))))
    assert max(pos)<.002 and max(ang)<.01
    return {'samples':len(pos),'max_xyz_m':max(pos),'max_angle_rad':max(ang)}


def detour(c):
    mid = np.array([0.,.65,-.45,.1,.4,0.])
    start,goal = mid.copy(),mid.copy()
    start[0],goal[0] = -.70,.70
    c.execute_plan(c.plan_joints(target(start)))
    p = c.get_tcp_pose(target(mid)).pose
    c.apply([box('route_probe',[.10]*3,p)])
    try:
        assert c.check_collision(target(mid))
        assert not c.check_collision(target(goal))
        try:
            c.plan_joints(target(mid))
        except ValueError:
            pass
        else:
            raise AssertionError('Colliding goal accepted')
        for attempt in range(5):
            try:
                plan = c.plan_joints(target(goal))
                c.validate_path(deserialize_message(plan.payload, RobotTrajectory),c.get_robot_state())
                break
            except ValueError:
                if attempt == 4:
                    raise
        traj = deserialize_message(plan.payload, RobotTrajectory)
        count = c.validate_path(traj,c.get_robot_state())
        pub = c.create_publisher(DisplayTrajectory,'/display_planned_path',10)
        time.sleep(.2)
        pub.publish(DisplayTrajectory(model_id='rc10',trajectory_start=c.get_robot_state(),trajectory=[traj]))
        if os.getenv('RC10_CAPTURE') == '1':
            marker_pub = c.create_publisher(Marker,'/route_trace',10)
            marker = Marker(type=Marker.LINE_STRIP,ns='tcp_path',id=0)
            marker.header.frame_id = 'world'
            marker.scale.x = .012
            marker.color.r,marker.color.g,marker.color.b,marker.color.a = 1.,.72,.1,1.
            for pt in traj.joint_trajectory.points:
                q = dict(zip(traj.joint_trajectory.joint_names,pt.positions))
                marker.points.append(c.get_tcp_pose(q).pose.position)
            marker_pub.publish(marker)
            time.sleep(.5)
            subprocess.run(['ffmpeg','-loglevel','error','-y','-f','x11grab','-video_size','1240x850',
                            '-i',os.environ['DISPLAY'],'-frames:v','1','artifacts/rviz-detour.png'],check=True)
        c.execute_plan(plan)
        time.sleep(1.)
        return {'direct_midpoint_collides':True,'validated_samples':count,'max_increment_rad':.025,
                'goal_error_rad':float(max(abs(values(c)-goal)))}
    finally:
        c.remove('route_probe')


def negative(c):
    unreachable = c.get_tcp_pose()
    unreachable.pose.position.z = 5.
    try:
        c.plan_pose(unreachable)
    except ValueError:
        pass
    else:
        raise AssertionError('Unreachable pose accepted')
    q = values(c)
    q[0] = -.8 if q[0] > 0 else .8
    plan = c.plan_joints(target(q))
    errors = []
    def execute():
        try:
            c.execute_plan(plan)
        except ValueError as exc:
            errors.append(str(exc))
    worker = Thread(target=execute)
    worker.start()
    deadline = time.monotonic()+15
    while not c.active and time.monotonic()<deadline:
        time.sleep(.01)
    time.sleep(.15)
    canceled = c.cancel()
    worker.join()
    assert canceled and errors, (canceled,errors)
    try:
        c.execute_plan(plan)
    except ValueError:
        pass
    else:
        raise AssertionError('Consumed plan accepted')
    # Verify a changed scene invalidates the plan even when the new box is distant.
    q = values(c)
    q[5] += .06
    plan = c.plan_joints(target(q))
    distant = Pose()
    distant.position.z = 4.
    c.apply([box('revision_probe',[.05]*3,distant)])
    try:
        try:
            c.execute_plan(plan)
        except ValueError as exc:
            assert 'Scene' in str(exc), exc
        else:
            raise AssertionError('Scene-stale plan accepted')
    finally:
        c.remove('revision_probe')
    return {'changed_scene_rejected': True,'unreachable_rejected':True,'consumed_rejected':True,'cancel_result':errors}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode',choices=['mock','sim'],required=True)
    parser.add_argument('--only',choices=['motion','kinematics','detour','negative'])
    args = parser.parse_args()
    out = Path('artifacts')
    out.mkdir(exist_ok=True)
    rclpy.init()
    client = RC10()
    history = []
    def record(msg):
        history.append([msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,*msg.reference.positions,*msg.feedback.positions])
    client.create_subscription(JointTrajectoryControllerState,'/arm_controller/controller_state',record,10)
    results = {}
    try:
        for fn in (kinematics,motion,detour,negative):
            if args.only and args.only != fn.__name__:
                continue
            try:
                results[fn.__name__] = dict(status='PASS',**fn(client))
            except Exception as exc:
                results[fn.__name__] = dict(status='FAIL',error=repr(exc))
            print(fn.__name__,results[fn.__name__],flush=True)
    finally:
        client.close()
        rclpy.shutdown()
    stem = args.mode + ('-'+args.only if args.only else '')
    (out/(stem+'.json')).write_text(json.dumps(results,indent=2))
    if history:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        data = np.array(history)
        fig,axes = plt.subplots(3,2,figsize=(10,7),sharex=True)
        for i,ax in enumerate(axes.flat):
            ax.plot(data[:,0]-data[0,0],data[:,1+i],label='Reference')
            ax.plot(data[:,0]-data[0,0],data[:,7+i],'--',label='Feedback')
            ax.set_title(ARM[i]); ax.set_ylabel('rad')
        axes[0,0].legend()
        for ax in axes[-1]: ax.set_xlabel('t, s')
        fig.tight_layout(); fig.savefig(out/(stem+'-joints.png'));plt.close(fig)
    if any(v['status']!='PASS' for v in results.values()):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
