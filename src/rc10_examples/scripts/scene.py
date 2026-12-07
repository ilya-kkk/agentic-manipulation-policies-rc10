#!/usr/bin/env python3
from pathlib import Path
import xml.etree.ElementTree as ET
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from rc10_examples.client import RC10, box


def main():
    rclpy.init()
    client = RC10()
    world = Path(get_package_share_directory('rc10_simulation')) / 'worlds/workcell.sdf'
    objects = []
    for model in ET.parse(world).findall('.//world/model'):
        size = model.findtext('link/collision/geometry/box/size')
        if model.findtext('static') != 'true' or not size:
            continue
        pose = Pose()
        pose.position.x,pose.position.y,pose.position.z = map(float,model.findtext('pose').split()[:3])
        pose.orientation.w = 1.
        objects.append(box(model.get('name'), map(float,size.split()),pose))
    try:
        client.apply(objects)
        print('Installed scene:', [o.id for o in objects],flush=True)
    finally:
        client.close()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
