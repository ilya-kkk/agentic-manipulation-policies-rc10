#!/usr/bin/env python3
"""Run the integration suite in an isolated ROS domain with fresh simulation state."""
import os
from pathlib import Path
import signal
import subprocess
import time
from datetime import datetime
import rclpy
from controller_manager_msgs.srv import ListControllers
from moveit_msgs.srv import GetPlanningScene
from rc10_examples.client import RC10


def ready():
    rclpy.init()
    c = RC10()
    try:
        until = time.monotonic()+120
        req = GetPlanningScene.Request()
        req.components.components = 8
        while time.monotonic()<until:
            controllers = c.call(ListControllers,'/controller_manager/list_controllers', ListControllers.Request())
            active = {ctrl.name for ctrl in controllers.controller if ctrl.state=='active'}
            objects = c.call(GetPlanningScene,'/get_planning_scene',req).scene.world.collision_objects
            if {'joint_state_broadcaster','arm_controller','gripper_controller'}<=active and any(o.id=='table' for o in objects):
                c.get_robot_state()
                return
            time.sleep(.25)
        raise TimeoutError('Controllers or scene unavailable')
    finally:
        c.close();rclpy.shutdown()


def run(mode,commands):
    with open(f'{mode}-launch.log','w') as log:
        proc = subprocess.Popen(['ros2','launch','rc10_bringup','bringup.launch.py','mode:='+mode,'gui:=false'],
                                stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            ready()
            for package,script,*args in commands:
                cmd = ['ros2','run','rc10_'+package,script+'.py',*args]
                print(' '.join(cmd),flush=True)
                with open(mode+'-'+script+'.log','w') as out:
                    subprocess.run(cmd,stdout=out,stderr=subprocess.STDOUT,check=True,timeout=420)
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try:
                    proc.wait(25)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGTERM)
                    proc.wait(10)


def main():
    directory = Path('artifacts/runs') / datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    directory.mkdir(parents=True)
    print(directory.resolve(),flush=True)
    os.chdir(directory)
    Path('artifacts').mkdir()
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['ROS_DOMAIN_ID'] = '94'
    os.environ['GZ_PARTITION'] = 'rc10_suite_'+str(os.getpid())
    with open('model.log','w') as log:
        subprocess.run(['ros2','run','rc10_tests','model.py'],stdout=log,check=True)
    for mode in ('mock','sim'):
        cmds = [('tests','frames','--mode',mode),('tests','acceptance','--mode',mode)]
        if mode=='sim':
            cmds += [('tests','perception'),('examples','pick_place','--record'),('tests','obstacle')]
        run(mode,cmds)
    print('PASS',flush=True)


if __name__=='__main__':
    main()
