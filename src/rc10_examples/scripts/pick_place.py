#!/usr/bin/env python3
"""Contact-only transport; Gazebo pose feedback provides the test oracle."""
import argparse
import json
import time
import subprocess
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data
from pathlib import Path
import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import AllowedCollisionEntry, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from rc10_examples.client import ARM, RC10, box


def finger_contact(c, name, allow):
    request = GetPlanningScene.Request()
    request.components.components = 128
    acm = c.call(GetPlanningScene,'/get_planning_scene',request).scene.allowed_collision_matrix
    for entry in [name,'left_finger_pad','right_finger_pad']:
        if entry not in acm.entry_names:
            acm.entry_names.append(entry)
            for row in acm.entry_values:
                row.enabled.append(False)
            acm.entry_values.append(AllowedCollisionEntry(enabled=[False]*len(acm.entry_names)))
    i = acm.entry_names.index(name)
    for finger in ('left_finger_pad','right_finger_pad'):
        j = acm.entry_names.index(finger)
        acm.entry_values[i].enabled[j] = allow
        acm.entry_values[j].enabled[i] = allow
    scene = PlanningScene(is_diff=True,allowed_collision_matrix=acm)
    scene.robot_state.is_diff = True
    assert c.call(ApplyPlanningScene,'/apply_planning_scene',ApplyPlanningScene.Request(scene=scene)).success


def truth(c,name):
    return c.sample(PoseStamped,'/truth/'+name).pose


def go(c,x,y,z,linear=False):
    goal = PoseStamped()
    goal.header.frame_id = 'world'
    goal.pose.position.x,goal.pose.position.y,goal.pose.position.z = x,y,z
    goal.pose.orientation.x,goal.pose.orientation.w = 1.,0.
    print('TCP target',x,y,z,flush=True)
    if linear:
        plan = c.plan_pose(goal,'LIN')
    else:
        # Keep the downward-facing wrist on the elbow-up branch above the table.
        seed = dict(zip(ARM,[2.5,.1,1.7,.1,-1.57,1.]))
        plan = c.plan_joints(c.ik(goal,seed))

    c.execute_plan(plan)
    actual = c.get_tcp_pose().pose.position
    assert np.linalg.norm([actual.x-x,actual.y-y,actual.z-z]) < .015, actual


def pick(c,name,drop_x,drop_y):
    initial = truth(c,name)
    x,y,z = initial.position.x,initial.position.y,initial.position.z
    c.apply([box(name,[.04]*3,initial)])
    finger_contact(c,name,True)
    c.open_gripper()
    finger_contact(c,name,False)
    go(c,x,y,z+.18)
    go(c,x,y,z+.014,True)
    finger_contact(c,name,True)
    attached = False
    try:
        c.close_gripper(.016)
        # Attach only collision geometry. Gazebo continues integrating contact forces.
        go(c,x,y,z+.039,True)
        measured = truth(c,name)
        assert measured.position.z-z > .012, ("No contact lift", measured.position)
        c.attach(box(name,[.04]*3,measured))
        attached = True
        go(c,x,y,z+.16,True)
        lifted = truth(c,name)
        assert lifted.position.z-z > .10, ('cube did not lift',lifted.position)
        go(c,drop_x,drop_y,.49)
        carried = truth(c,name)
        assert np.hypot(carried.position.x-drop_x,carried.position.y-drop_y)<.035, carried.position
        c.open_gripper()
        c.detach(name)
        attached = False
        time.sleep(1.0)
        final = truth(c,name)
        assert abs(final.position.x-.64)<.085 and abs(final.position.y-.28)<.085 and .335<final.position.z<.39, final
        c.apply([box(name,[.04]*3,final)])
        return dict(cube=name,start=[x,y,z],lift_m=lifted.position.z-z,
                    landing=[final.position.x,final.position.y,final.position.z])
    finally:
        if attached:
            c.detach(name)
        finger_contact(c,name,False)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cube',choices=['red','green','blue','all'],default='all')
    parser.add_argument('--record',action='store_true',help='Save the live simulated RGB stream as MP4')
    args = parser.parse_args()
    rclpy.init()
    c = RC10()
    results = []
    video = None
    if args.record:
        Path('artifacts').mkdir(exist_ok=True)
        def record(image):
            nonlocal video
            if image.encoding != 'rgb8':
                return
            if video is None:
                video = subprocess.Popen(['ffmpeg','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24',
                                          '-s',f'{image.width}x{image.height}','-r','8','-i','-','-c:v','libx264','-pix_fmt','yuv420p',
                                          'artifacts/pick-place.mp4'],stdin=subprocess.PIPE)
            video.stdin.write(image.data)
        c.create_subscription(Image,'/camera/color/image_raw',record,qos_profile_sensor_data)
    try:
        for i,col in enumerate(('red','green','blue')):
            if args.cube in ('all',col):
                results.append(pick(c,'cube_'+col,.59+i*.05,.28))
                print(results[-1],flush=True)
    finally:
        Path('artifacts').mkdir(exist_ok=True)
        Path('artifacts/pick-'+args.cube+'.json').write_text(json.dumps(results,indent=2))
        c.close()
        if video:
            video.stdin.close()
            if video.wait()!=0:
                raise RuntimeError("Video encoding failed")
        rclpy.shutdown()


if __name__ == '__main__':
    main()
