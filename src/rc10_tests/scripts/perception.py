#!/usr/bin/env python3
"""Measure optical cloud against depth and camera calibration at the central pixel."""
import json
from pathlib import Path
import numpy as np
import rclpy
from sensor_msgs.msg import CameraInfo
from sensor_msgs_py import point_cloud2
from moveit_msgs.srv import GetPlanningScene
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from rc10_examples.client import RC10


def main():
    rclpy.init()
    c = RC10()
    try:
        rgb,depth,cloud = c.get_rgb(),c.get_depth(),c.get_pointcloud()
        info = [c.sample(CameraInfo,'/camera/'+s+'/camera_info') for s in ('color','depth')]
        assert all(m.header.frame_id=='camera_optical_frame' for m in (rgb,depth,cloud,*info))
        assert np.allclose(info[0].k,info[1].k)
        assert rgb.encoding=='rgb8' and depth.encoding=='32FC1'
        image = np.frombuffer(rgb.data,np.uint8).reshape(rgb.height,rgb.width,3)
        distances = np.frombuffer(depth.data,'<f4').reshape(depth.height,depth.width)
        points = point_cloud2.read_points_numpy(cloud,field_names=['x','y','z']).reshape(depth.height,depth.width,3)
        row,col = depth.height//2, depth.width//2
        center = points[row,col,:]
        assert abs(float(center[2]-distances[row,col]))<.01 and max(abs(center[:2]))<.01
        # Central optical ray intersects the horizontal tabletop at world z=0.30.
        expected = (1.55-.30)/np.sin(.82)
        assert abs(center[2]-expected)<.025
        req = GetPlanningScene.Request()
        req.components.components = 32
        octree = c.call(GetPlanningScene,'/get_planning_scene',req).scene.world.octomap.octomap
        assert octree.data and octree.resolution>0
        data = dict(shape=list(image.shape),finite_depth=int(np.isfinite(distances).sum()),
                    finite_points=int(np.isfinite(points).all(axis=2).sum()),optical_center=center.tolist(),
                    depth_center_m=float(distances[row,col]),table_expected_m=expected,
                    octomap_bytes=len(octree.data),octomap_resolution=octree.resolution)
        assert data['finite_points']>5000 and data['finite_depth']>5000 and image.std()>2
        print(json.dumps(data),flush=True)
        Path('artifacts/camera.json').write_text(json.dumps(data,indent=2))
        fig = plt.figure(figsize=(12,4))
        ax=fig.add_subplot(131);ax.imshow(image);ax.set_title('RGB');ax.axis('off')
        ax=fig.add_subplot(132);ax.imshow(distances,vmin=.3,vmax=2.5,cmap='viridis');ax.set_title('Depth, 0.3–2.5 m');ax.axis('off')
        ax=fig.add_subplot(133,projection='3d')
        cloud_xyz=points[::6,::6,:].reshape(-1,3)
        ax.scatter(cloud_xyz[:,0],cloud_xyz[:,2],-cloud_xyz[:,1],s=1,c=image[::6,::6,:].reshape(-1,3)/255.)
        ax.set_title('Point cloud');ax.set_xlabel('Right, m');ax.set_ylabel('Forward, m');ax.set_zlabel('Up, m')
        fig.tight_layout();fig.savefig('artifacts/rgbd-cloud.png',dpi=150)
    finally:
        c.close();rclpy.shutdown()


if __name__=='__main__':
    main()
