#!/usr/bin/env python3
"""Add a physical obstacle only in Gazebo. Verify the resulting octomap constraint."""
import json
from pathlib import Path
import subprocess
import time
import rclpy
from geometry_msgs.msg import PoseStamped
from ros_gz_interfaces.msg import Contacts
from rc10_examples.client import ARM, RC10
from rclpy.qos import qos_profile_sensor_data


def gz_service(service, req_type, request):
    res = subprocess.run(['gz','service','-s','/world/workcell/'+service,'--reqtype','gz.msgs.'+req_type,
                          '--reptype','gz.msgs.Boolean','--timeout','5000','--req',request],
                         capture_output=True,text=True,check=True)
    if 'data: true' not in res.stdout:
        raise RuntimeError(res.stdout+res.stderr)


def main():
    rclpy.init()
    c = RC10()
    spawned = False
    try:
        pose = PoseStamped()
        pose.header.frame_id = 'world'
        pose.pose.position.x,pose.pose.position.y,pose.pose.position.z = .64,-.18,.72
        pose.pose.orientation.x,pose.pose.orientation.w = 1.,0.
        mid = c.ik(pose,dict(zip(ARM,[2.5,.1,1.7,.1,-1.57,1.])))
        start,goal = dict(mid),dict(mid)
        start[ARM[0]] -= .40
        goal[ARM[0]] += .40
        if max(abs(start[ARM[0]]),abs(goal[ARM[0]]))>3.13:
            raise ValueError(f'No joint margin: {mid}')
        c.execute_plan(c.plan_joints(start))
        assert not c.check_collision(mid), 'midpoint was already obstructed'
        # No ApplyPlanningScene call here; detection must come from the RGB-D camera.
        sdf = """<sdf version="1.9"><model name="vision_probe"><static>true</static>
        <pose>.64 -.18 .72 0 0 0</pose><link name="body">
        <collision name="surface"><geometry><box><size>.12 .12 .12</size></box></geometry></collision>
        <visual name="visual"><geometry><box><size>.12 .12 .12</size></box></geometry>
        <material><ambient>1 .1 .1 1</ambient><diffuse>1 .1 .1 1</diffuse></material></visual>
        <sensor name="contact" type="contact"><always_on>true</always_on><topic>/probe/contacts</topic>
        <contact><topic>/probe/contacts</topic><collision>surface</collision></contact></sensor></link></model></sdf>"""
        gz_service('create','EntityFactory','sdf: '+json.dumps(sdf))
        spawned = True
        deadline = time.monotonic()+15
        while not c.check_collision(mid):
            if time.monotonic()>deadline:
                raise RuntimeError('No occupied voxels at probe')
            time.sleep(.15)
        contacts = c.validity(c.state(mid)).contacts
        bodies = [(r.contact_body_1,r.contact_body_2) for r in contacts]
        assert any('<octomap>' in pair for pair in bodies), bodies
        events = []
        sub = c.create_subscription(Contacts,'/probe/contacts',lambda msg:events.extend(msg.contacts),qos_profile_sensor_data)
        gz_info = subprocess.check_output(['gz','topic','-i','-t','/probe/contacts'],text=True)
        assert 'Publishers [Address' in gz_info and 'gz.msgs.Contacts' in gz_info.split('Subscribers')[0], gz_info
        for attempt in range(5):
            try:
                c.execute_plan(c.plan_joints(goal))
                break
            except ValueError:
                if attempt==4:
                    raise
        time.sleep(.5)
        js = c.get_robot_state().joint_state
        error = max(abs(js.position[js.name.index(n)]-goal[n]) for n in ARM)
        assert error<.012 and not events, (error,len(events))
        result = dict(blocked_by=bodies,physical_contacts=len(events),goal_error_rad=error,contact_topic=gz_info)
        print(result)
        Path('artifacts/physical-obstacle.json').write_text(json.dumps(result,indent=2))
    finally:
        if spawned:
            gz_service('remove','Entity','name: "vision_probe" type: MODEL')
        c.close();rclpy.shutdown()


if __name__=='__main__':
    main()
