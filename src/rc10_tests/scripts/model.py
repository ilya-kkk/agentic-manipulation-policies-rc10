#!/usr/bin/env python3
"""Check CAD joint frames and STL bounds against the expanded simulation model."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import xacro
from ament_index_python.packages import get_package_share_directory

p = Path(get_package_share_directory('rc10_description'))
model = ET.fromstring(xacro.process_file(str(p/'urdf/rc10.urdf.xacro')).toxml())
joints = [j for j in model.findall('joint') if j.get('type')=='revolute']
expected = [[0,0,.089],[-.0945,0,.0795],[.61,-.00025,0],[.5502,-.00025,-.0118],[.0808,0,.059],[.0808,0,.059]]
angles = [[0,0,1.5708],[3.1416,-1.5708,3.1416],[-3.1416,0,0],[-3.1416,0,0],[0,1.5708,0],[1.5708,0,1.5708]]
assert len(joints)==6
for j,xyz,rpy,sign in zip(joints,expected,angles,[1,-1,-1,-1,-1,1],strict=True):
    assert np.allclose(np.fromstring(j.find('origin').get('xyz'),sep=' '),xyz)
    assert np.allclose(np.fromstring(j.find('origin').get('rpy'),sep=' '),rpy)
    assert np.allclose(np.fromstring(j.find('axis').get('xyz'),sep=' '),[0,0,sign])
    assert float(j.find('limit').get('lower'))<0<float(j.find('limit').get('upper'))
    assert float(j.find('limit').get('velocity'))==.65
links = {}
for link in model.findall('link'):
    mesh = link.find('visual/geometry/mesh')
    if mesh is None:
        continue
    assert mesh.attrib==link.find('collision/geometry/mesh').attrib
    triangles = np.fromfile(p/'meshes'/Path(mesh.get('filename')).name,offset=84,
                            dtype=[('normal','<3f4'),('vertices','<(3,3)f4'),('attribute','<u2')])
    vertices = triangles['vertices'].reshape(-1,3)
    lo,hi = vertices.min(0),vertices.max(0)
    center = np.fromstring(link.find('inertial/origin').get('xyz'),sep=' ')
    assert np.all(lo<=center) and np.all(center<=hi)
    inertia=link.find('inertial/inertia')
    diag = sorted(float(inertia.get(k)) for k in ('ixx','iyy','izz'))
    assert diag[0]>0 and diag[0]+diag[1]>=diag[2]
    links[link.get('name')] = dict(triangles=len(triangles),min_xyz=lo.tolist(),max_xyz=hi.tolist(),
                                  mass_kg=float(link.find('inertial/mass').get('value')))
assert len(links)==7
print(json.dumps(links,indent=2))
