#!/usr/bin/env python3
import argparse
import json
import re
import subprocess
import time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.time import Time
from rclpy.duration import Duration
from tf2_ros import Buffer, TransformListener
from rc10_examples.client import RC10


def physical(link):
    text = subprocess.check_output(['gz','model','-m','rc10','-l',link],text=True)
    data = text.split('  - Pose [ XYZ (m) ] [ RPY (rad) ]:')[-1]
    return np.array([float(v) for v in re.findall(r'[-+]?\d+\.\d+',data)[:6]])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode',choices=['mock','sim'],required=True)
    args = parser.parse_args()
    rclpy.init()
    c = RC10()
    buf = Buffer()
    listener = TransformListener(buf,c)
    try:
        frames = ['base_link',*[f'link_{i}' for i in range(1,7)],'flange','tool0','tcp','left_finger','right_finger',
                  'wrist_camera_link','wrist_camera_optical_frame','j1_camera_link','j1_camera_optical_frame']
        if args.mode=='sim':
            frames.extend(['camera_link','camera_optical_frame'])
        for frame in frames:
            buf.lookup_transform('world',frame,Time(),Duration(seconds=5))
        result = dict(connected_frames=frames,joint_state_publishers=c.count_publishers('/joint_states'))
        assert result['joint_state_publishers']==1
        if args.mode=='sim':
            q0 = np.array(c.get_robot_state().joint_state.position)
            base = physical('base_link')
            wrist = physical('link_6')
            t = buf.lookup_transform('world','link_6',Time()).transform
            p,r = t.translation,t.rotation
            rot = Rotation.from_quat([r.x,r.y,r.z,r.w])
            result.update(base_norm=float(np.linalg.norm(base)),rest_drift=float(max(abs(q0-c.get_robot_state().joint_state.position))),
                          wrist_position_error_m=float(np.linalg.norm(wrist[:3]-[p.x,p.y,p.z])),
                          wrist_angle_error_rad=float((rot.inv()*Rotation.from_euler('xyz',wrist[3:])).magnitude()))
            assert result['base_norm']<1e-5 and result['rest_drift']<.002
            assert result['wrist_position_error_m']<.002 and result['wrist_angle_error_rad']<.002
        print(result)
        Path('artifacts/frames-'+args.mode+'.json').write_text(json.dumps(result,indent=2))
    finally:
        c.close();rclpy.shutdown()


if __name__=='__main__':
    main()
