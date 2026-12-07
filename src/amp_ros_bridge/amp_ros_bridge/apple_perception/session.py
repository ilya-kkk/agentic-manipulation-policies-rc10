"""Perception lifecycle over Apple's PerceptionState. Gazebo truth is not an input."""
from __future__ import annotations

import dataclasses
import time

import numpy as np

from amp_ros_bridge.sensors import PerceptionLease

from .frames import observation_to_frame
from .runtime import AppleUnavailable, ensure_apple


class PerceptionUnavailable(RuntimeError):
    """The caller asked for coordinates that this revision will not serve."""


class SpatialPerception:
    """RC10 sensor adapter in front of the original Apple perception calls."""

    def __init__(self, embodiment):
        self.calls = []
        apple = ensure_apple()
        modules = apple["modules"]
        self._cloud = modules["amp.perception.cloud"]
        self._pipeline = modules["amp.perception.pipeline"]
        self._segment = modules["amp.perception.segment"]
        self._objects = modules["amp.perception.objects"]
        self._mesh = modules["amp.perception.mesh"]
        self._identity = modules["amp.perception.identity"]
        self._tools = modules["amp.perception.tools"]
        self._held = modules["amp.perception.held"]
        self._views = modules["amp.perception.views"]
        self._pointcloud = modules["amp.link.pointcloud"]
        self._params = modules["amp.perception.params"]
        params = self._call("params_for", self._params.params_for, embodiment)
        state_cls = modules["amp.perception.state"].PerceptionState
        self.state = self._call("PerceptionState", state_cls, embodiment=embodiment, params=params)
        self.embodiment = embodiment
        # Apple's 20 mm inflate plus 40 mm cover spheres delete a 30 mm cube at the TCP.
        # 4 mm still removes points inside the robot spheres and leaves the cube body.
        self.state.params = dataclasses.replace(self.state.params, robot_inflate=0.004)
        self._tighten_finger_spheres()
        self.lease = PerceptionLease()
        self.collision = {}
        self.last_scan = None
        self.last_group = None
        self.last_comparison = None
        self.apple_source = str(apple["source"])
        self.apple_pin = apple["pin"]

    def _call(self, _label, fn, /, *args, **kwargs):
        record = f"{getattr(fn, '__module__', '')}.{getattr(fn, '__qualname__', getattr(fn, '__name__', _label))}"
        self.calls.append(record)
        print(f"APPLE_CALL {record}", flush=True)
        return fn(*args, **kwargs)

    def read(self, rgb_frame_seq=None):
        return self.lease.read(rgb_frame_seq)

    def invalidate(self, reason):
        self.lease.invalidate(reason)

    def _require_fresh(self):
        if self.lease.status != "ok":
            raise PerceptionUnavailable(f"perception is {self.lease.status}: {self.lease.reason}")

    def _tighten_finger_spheres(self):
        """Finger cover spheres stay, but they may not grow across the grasp opening."""
        model = self.embodiment.spheres(self.embodiment.arm().name)
        radii = np.array(model.radius, dtype=np.float64, copy=True)
        for index, link_index in enumerate(model.link):
            name = model.link_names[int(link_index)]
            if "finger" in name:
                radii[index] = min(float(radii[index]), 0.01)
        model.radius = radii
        self.state.spheres = model

    def _object_payload(self, obj):
        payload = self._call("object_json", self._objects.object_json, obj)
        points = np.asarray(obj.points, np.float32).reshape(-1, 3)
        payload["points"] = points
        color = np.asarray(payload["color"], np.uint8).reshape(1, 3)
        payload["colors"] = np.repeat(color, len(points), axis=0) if len(points) else np.zeros((0, 3), np.uint8)
        return payload

    def _workspace(self):
        return self._call(
            "workspace_bounds", self._params.workspace_bounds, self.embodiment.spec.workspace)

    def _flange_ee(self):
        return np.asarray(self.embodiment.ee().T_flange_ee, np.float64).reshape(4, 4)

    def fuse(self, group, *, stride=1, max_depth=3.0, crop=True):
        if group.validity != "ok":
            raise PerceptionUnavailable(group.reason or group.validity)
        frames = {item.camera_id: observation_to_frame(item) for item in group.cameras}
        return self._call(
            "fuse_frames", self._cloud.fuse_frames, frames, stride=stride, max_depth=max_depth,
            crop=crop, workspace=self._workspace(), embodiment=self.embodiment)

    def reperceive(self, group, *, q, T_world_tcp, gripper_cmd=0, gripper_measured=(),
                   wanted=(), held=None, now=None, also_perceive=False):
        self.last_group = group
        if group.validity != "ok":
            self.lease.invalidate(group.reason or group.validity)
            return self.read()
        self.lease.begin_update()
        try:
            frames = {item.camera_id: observation_to_frame(item) for item in group.cameras}
            q = np.asarray(q, np.float64).reshape(-1)
            flange = self._flange_ee()
            tcp = np.asarray(T_world_tcp, np.float64).reshape(4, 4)
            scan = self._call(
                "scan_from_frames", self._tools.scan_from_frames, frames, q=q, T_flange_ee=flange,
                T_world_tcp=tcp, workspace=self._workspace(), embodiment=self.embodiment)
            self.last_scan = scan
            estimated = self._call(
                "estimate_table_z", self._cloud.estimate_table_z, scan.xyz,
                region=self.state.params.table)
            if estimated is None:
                table_z = float(self.state.params.table.fallback_z)
                table_source = "fallback_z"
            else:
                table_z = float(estimated[0])
                table_source = f"estimate_table_z:{int(estimated[1])}"
            if also_perceive:
                self._call(
                    "perceive", self._pipeline.perceive, scan.xyz, scan.rgb, cams=scan.cams, q=q,
                    T_flange_ee=flange, table_z_hint=table_z, params=self.state.params,
                    embodiment=self.embodiment, now=now)
            self._call(
                "perceive_pass", self._tools.perceive_pass, self.state, scan, table_z=table_z,
                held=held, wanted=tuple(wanted), now=now)
            self._publish(group, table_z, table_source, gripper_cmd, gripper_measured, tcp)
        except Exception as exc:
            self.lease.invalidate(f"{type(exc).__name__}: {exc}")
            raise
        self.last_comparison = self.compare_cluster()
        return self.read()

    def _publish(self, group, table_z, table_source, gripper_cmd, gripper_measured, tcp):
        perception = self.state.perception
        objects = [self._object_payload(obj) for obj in perception.objects.values()]
        for obj in perception.objects.values():
            previous = self.collision.get(obj.id, {})
            if previous.get("semantic_forgotten"):
                continue
            self.collision[obj.id] = {
                "verts": np.array(obj.verts, dtype=np.float64, copy=True),
                "faces": np.array(obj.faces, dtype=np.int64, copy=True),
                "semantic_forgotten": False,
            }
        grip = self._call(
            "grip_state", self._held.grip_state, gripper_cmd, tuple(gripper_measured),
            embodiment=self.embodiment)
        located = self._call("held_from", self._held.held_from, perception, tcp)
        held = {"grip_state": grip, "object_id": None if located is None else located["object"],
                "source": "amp.perception.held"}
        self.lease.publish(
            group.frame_seq, objects, held, list(perception.notes), table_z, table_source,
            {item.camera_id: item.validity for item in group.cameras}, time.time())

    def compare_cluster(self):
        """Same fused cloud into the existing depth clustering and into Apple's objects."""
        from amp_ros_bridge.perception import cluster

        if self.last_scan is None or self.state.perception is None or self.lease.table_z is None:
            raise PerceptionUnavailable("comparison needs a fresh fused cloud")
        xyz = np.asarray(self.last_scan.xyz, np.float32)
        rgb = np.asarray(self.last_scan.rgb, np.uint8)
        box = self.embodiment.spec.workspace.box
        found = cluster(xyz, rgb, workspace=(box[0], box[1], box[2], box[3], self.lease.table_z, box[5]))
        def brief(obj):
            return {"id": obj["id"], "label": obj["label"], "centroid": obj["centroid"],
                    "aabb": obj["aabb"], "n_points": obj["n_points"], "obb": obj.get("obb"),
                    "source": obj.get("source", "perception")}
        apple = [self._objects.object_json(obj) for obj in self.state.perception.objects.values()]
        return {"input_points": int(len(xyz)), "same_input": True,
                "rc10_clustering": [brief(obj) for obj in found], "apple": apple}

    def self_filter_mask(self, points, q):
        model = self.embodiment.spheres(self.embodiment.arm().name)
        self.calls.append("amp.geometry.embodiment.Embodiment.spheres")
        print("APPLE_CALL amp.geometry.embodiment.Embodiment.spheres", flush=True)
        spheres = self._call(
            "robot_spheres", self._cloud.robot_spheres, np.asarray(q, np.float64),
            self._flange_ee(), model, embodiment=self.embodiment)
        return self._call(
            "remove_robot", self._cloud.remove_robot, np.asarray(points, np.float64), spheres,
            self.state.params.robot_inflate)

    def clean(self, xyz, rgb, table_z, q):
        return self._call(
            "clean_cloud", self._cloud.clean_cloud, xyz, rgb, float(table_z),
            q=np.asarray(q, np.float64), T_flange_ee=self._flange_ee(),
            params=self.state.params, spheres=self.embodiment.spheres(self.embodiment.arm().name),
            embodiment=self.embodiment)

    def segment(self, point, *, radius=0.02, color_tol=None, label=None, kind=None):
        self._require_fresh()
        obj = self._call(
            "segment", self._tools.segment, self.state, self.last_scan, np.asarray(point, np.float64),
            radius=radius, color_tol=color_tol, label=label, kind=kind)
        self._after_edit()
        return self._objects.object_json(obj)

    def define(self, *, box=None, points=None, label=None, kind=None, replace=()):
        self._require_fresh()
        obj = self._call(
            "define_object", self._tools.define_object, self.state, self.last_scan, box=box,
            points=points, label=label, kind=kind, replace=tuple(replace))
        self._after_edit()
        return self._objects.object_json(obj)

    def forget(self, oid):
        """Drop the semantic id. Collision vertices already stored stay stored."""
        self._require_fresh()
        obj = self.state.perception.objects.get(oid)
        if obj is None:
            raise PerceptionUnavailable(f"unknown object {oid}")
        verts = np.array(obj.verts, dtype=np.float64, copy=True)
        faces = np.array(obj.faces, dtype=np.int64, copy=True)
        self._call("forget_object", self._tools.forget_object, self.state, oid)
        self.collision[oid] = {"verts": verts, "faces": faces, "semantic_forgotten": True}
        self._after_edit()
        return {"ok": True, "id": oid, "collision_retained": True,
                "collision_vertices": int(len(verts))}

    def object_points(self, oid):
        self._require_fresh()
        return self._call("points_of", self._tools.points_of, self.state, oid)

    def locate(self, point, max_dist=0.03):
        self._require_fresh()
        point = np.asarray(point, np.float64).reshape(3)
        oid = self._call("object_at", self._objects.object_at, self.state.perception, point, max_dist)
        distance = None
        if oid is not None:
            pts = np.asarray(self.state.perception.objects[oid].points, np.float64)
            distance = float(np.linalg.norm(pts - point, axis=1).min())
        return {"id": oid, "distance_m": distance, "point": point.tolist(), "normal": None}

    def locate_pixel(self, observation, u, v, max_dist=0.03):
        self._require_fresh()
        if observation.validity != "ok":
            raise PerceptionUnavailable(observation.reason)
        point, depth, normal = self._call(
            "pick_point", self._pointcloud.pick_point, np.array(observation.depth, copy=True),
            np.array(observation.depth_intrinsics, copy=True),
            np.array(observation.camera_pose, copy=True), float(u), float(v))
        if point is None:
            return {"id": None, "distance_m": None, "point": None, "normal": None, "depth": depth}
        found = self.locate(point, max_dist)
        found["normal"] = None if normal is None else np.asarray(normal, np.float64).tolist()
        found["depth"] = None if depth is None else float(depth)
        found["point"] = np.asarray(point, np.float64).tolist()
        return found

    def note_release(self, oid, center, verts, faces, color):
        self._call("note_release", self.state.note_release, oid, center, verts, faces, color)

    def pick_signature(self, oid):
        self._require_fresh()
        return self._call("pick_signature", self._held.pick_signature, self.state.perception, oid)

    def reconstruct(self, points, rgb):
        """Direct mesh and segment calls on an array, using the RC10 parameter object."""
        params = self.state.params
        pts = np.asarray(points, np.float64).reshape(-1, 3)
        colors = np.asarray(rgb, np.float64).reshape(-1, 3)
        box = self._call("obb", self._objects.obb, pts)
        pos, col, _inv = self._call("voxelize", self._segment.voxelize, pts, colors, params.voxel)
        view = self._call("viewpoints", self._views.viewpoints, pos, (), None)
        labels, _pairs = self._call(
            "segment_voxels", self._segment.segment_voxels, pos, col, True, view, params)
        grown = self._call(
            "region_grow", self._segment.region_grow, pts, colors, 0, 0.02, params=params)
        height = self._call("heightmap", self._mesh.heightmap, pts, self.lease.table_z or 0.30, params, None)
        mesh = None
        if height is not None:
            floors = self._call("bottoms", self._mesh.bottoms, [height], self.lease.table_z or 0.30, params)
            mesh = self._call("extrude", self._mesh.extrude, height, floors[0], params)
        return {"obb": box, "segments": int(len(np.unique(labels))), "region_points": int(len(grown)),
                "mesh_vertices": None if mesh is None else int(len(mesh[0]))}

    def track_ids(self, signatures):
        return self._call(
            "assign_ids", self._identity.assign_ids, signatures, self.state.perception, None,
            time.time(), self.state.params)

    def _after_edit(self):
        perception = self.state.perception
        objects = [self._object_payload(obj) for obj in perception.objects.values()]
        for obj in perception.objects.values():
            if self.collision.get(obj.id, {}).get("semantic_forgotten"):
                continue
            self.collision[obj.id] = {
                "verts": np.array(obj.verts, dtype=np.float64, copy=True),
                "faces": np.array(obj.faces, dtype=np.int64, copy=True),
                "semantic_forgotten": False,
            }
        held = self.lease._held
        self.lease.publish(
            self.lease.frame_seq, objects, held, list(perception.notes), self.lease.table_z,
            self.lease.table_source, self.lease.cameras, time.time())


def require_apple():
    try:
        return ensure_apple()
    except AppleUnavailable:
        raise
