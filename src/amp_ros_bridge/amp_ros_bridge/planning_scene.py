"""Planning-scene bookkeeping for the RC10 manipulation path.

Static geometry, observed dynamic geometry, semantic identity, attachments,
the allowed-collision matrix, and occupancy are stored as separate facts.
A snapshot is a frozen copy: later edits of the live scene do not change it.

Gazebo model poses and `/truth` are not inputs. Semantic forget does not
remove collision geometry. A hypothetical check must call
`apply_hypothesis` on a snapshot and must not call the mutators below.
"""

from __future__ import annotations

import hashlib
import time
import uuid
import xml.etree.ElementTree as ET
from dataclasses import dataclass, replace
from typing import Mapping

from .gripper_model import PAD_LINKS

# Stock OperationContext does not yet carry cancellation_event. Callers that
# have only the unmerged type cannot be treated as integrated.
INTEGRATED = False

# Adjacent pairs from rc10.srdf. These are the default ACM, not a lease.
SRDF_ALLOWED = (
    ("base_link", "link_1"),
    ("link_1", "link_2"),
    ("link_2", "link_3"),
    ("link_3", "link_4"),
    ("link_4", "link_5"),
    ("link_5", "link_6"),
    ("link_6", "tool0"),
    ("tool0", "left_finger"),
    ("tool0", "right_finger"),
    ("left_finger", "right_finger"),
    ("left_finger", "left_finger_pad"),
    ("right_finger", "right_finger_pad"),
    ("left_finger_pad", "right_finger_pad"),
    ("flange", "wrist_camera_link"),
    ("link_6", "wrist_camera_link"),
    ("tool0", "wrist_camera_link"),
    ("left_finger", "wrist_camera_link"),
    ("right_finger", "wrist_camera_link"),
    ("link_1", "j1_camera_link"),
    ("link_2", "j1_camera_link"),
    ("link_3", "j1_camera_link"),
)

FORBIDDEN_SOURCES = frozenset({
    "gazebo", "ground_truth", "truth", "gz_model", "/truth", "simulator_truth", "model_pose",
})

# Reasons that delete a body. forget, a failed plan, and "to make the check pass"
# are not in this set.
REMOVE_REASONS = frozenset({
    "left_workspace", "merged", "operator_remove", "attached_transfer", "candidate_retired", "observation_replaced",
})

STATIC_KINDS = frozenset({
    "table", "base", "floor", "container", "fixture", "stationary_obstacle",
})


class SceneError(ValueError):
    """The requested scene edit is refused."""


class MotionBlocked(RuntimeError):
    """ACM restore was not confirmed, so another motion must not start."""


class OperationCancelled(RuntimeError):
    """The operation's cancellation event or deadline fired."""


class _Unset:
    pass


UNSET = _Unset()


def _pair(a, b):
    left, right = str(a), str(b)
    return (left, right) if left <= right else (right, left)


def _round(values, digits=4):
    return tuple(round(float(value), digits) for value in values)


@dataclass(frozen=True)
class Box:
    size: tuple
    pose: tuple
    frame: str = "world"

    def __post_init__(self):
        if len(self.size) != 3 or len(self.pose) != 7:
            raise SceneError("box size is xyz and pose is xyz, qw, qx, qy, qz")
        object.__setattr__(self, "size", tuple(float(v) for v in self.size))
        object.__setattr__(self, "pose", tuple(float(v) for v in self.pose))


@dataclass(frozen=True)
class SceneObject:
    collision_id: str
    semantic_id: str | None
    role: str
    kind: str
    box: Box
    source: str
    forgotten: bool = False
    parent_link: str | None = None
    confirmed: bool = False


@dataclass(frozen=True)
class OccupancyRecord:
    """Identity of the octomap layer. An empty map is not a working backend."""

    representation: str
    frame: str | None
    resolution_m: float | None
    byte_length: int | None
    stamp_ns: int | None
    digest: str | None
    source: str
    cells_present: bool | None

    @staticmethod
    def not_read():
        return OccupancyRecord("none", None, None, None, None, None, "not_read", None)

    def working_backend(self):
        return bool(self.cells_present) and self.representation == "octomap"


@dataclass(frozen=True)
class CollisionPermissionLease:
    lease_id: str
    object_id: str
    finger_links: tuple
    original: tuple
    episode_id: str
    operation_id: str
    status: str
    deadline: float | None


@dataclass(frozen=True)
class PlanningSceneSnapshot:
    revision: int
    static_geometry: tuple
    observed_dynamic_geometry: tuple
    attached_objects: tuple
    candidate_objects: tuple
    acm: tuple
    occupancy: OccupancyRecord
    source: str
    snapshot_time: float
    semantic_index: tuple
    motion_allowed: bool
    motion_block_reason: str | None

    def identity(self):
        """Collision identity. A hash of ids alone is not this value."""

        def pack(objects):
            return tuple(sorted(
                (obj.collision_id, obj.role, bool(obj.confirmed), bool(obj.forgotten),
                 _round(obj.box.size), _round(obj.box.pose), obj.box.frame, obj.parent_link)
                for obj in objects))

        occ = self.occupancy
        return (
            pack(self.static_geometry),
            pack(self.observed_dynamic_geometry),
            pack(self.attached_objects),
            pack(self.candidate_objects),
            tuple(self.acm),
            (occ.representation, occ.frame,
             None if occ.resolution_m is None else round(float(occ.resolution_m), 6),
             occ.byte_length, occ.digest, occ.cells_present, occ.source),
        )


def apply_hypothesis(snapshot, held=UNSET, ignore=(), tcp_pose=None):
    """Return a new snapshot. The caller's snapshot object is not edited."""
    if not isinstance(snapshot, PlanningSceneSnapshot):
        raise SceneError("hypothesis requires a PlanningSceneSnapshot")
    ignore_ids = {str(item) for item in ignore}
    static = list(snapshot.static_geometry)
    dynamic = list(snapshot.observed_dynamic_geometry)
    attached = list(snapshot.attached_objects)
    candidates = list(snapshot.candidate_objects)

    def kept(obj):
        return obj.collision_id not in ignore_ids and (obj.semantic_id or "") not in ignore_ids

    if ignore_ids:
        static = [obj for obj in static if kept(obj)]
        dynamic = [obj for obj in dynamic if kept(obj)]
        attached = [obj for obj in attached if kept(obj)]
        candidates = [obj for obj in candidates if kept(obj)]
    if held is False:
        attached = []
        candidates = []
    elif isinstance(held, str):
        found = next((obj for obj in (*dynamic, *attached, *candidates) if _names(obj, held)), None)
        if found is None:
            raise SceneError(f"unknown held object {held}")
        promoted = _as_held(found, tcp_pose)
        dynamic = [obj for obj in dynamic if not _names(obj, held)]
        candidates = [obj for obj in candidates if not _names(obj, held)]
        attached = [obj for obj in attached if not _names(obj, held)]
        attached.append(promoted)
    elif held is not UNSET and held is not None:
        raise SceneError("held must be omitted, None, False, or an object id")
    return replace(
        snapshot,
        static_geometry=tuple(static),
        observed_dynamic_geometry=tuple(dynamic),
        attached_objects=tuple(attached),
        candidate_objects=tuple(candidates),
        source="hypothetical",
    )


def _as_held(obj, tcp_pose):
    """Parent an object to the TCP without inventing a grasp offset."""
    if obj.box.frame == "tcp":
        box = obj.box
    elif tcp_pose is None:
        raise SceneError("held hypothesis needs the tcp pose of the configuration being checked")
    else:
        local = _into_tcp(tcp_pose, obj.box.pose[:3])
        box = replace(obj.box, pose=(*local, *obj.box.pose[3:]), frame="tcp")
    return replace(obj, role="attached", confirmed=True, parent_link="tcp", box=box)


def _into_tcp(tcp_pose, point):
    x, y, z, qw, qx, qy, qz = (float(v) for v in tcp_pose)
    rotation = (
        (1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)),
        (2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)),
        (2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)),
    )
    dx, dy, dz = float(point[0]) - x, float(point[1]) - y, float(point[2]) - z
    return tuple(
        rotation[0][col] * dx + rotation[1][col] * dy + rotation[2][col] * dz
        for col in range(3)
    )


def _names(obj, name):
    return obj.collision_id == name or obj.semantic_id == name


def _source_forbidden(source):
    text = str(source or "").strip().lower()
    return text in FORBIDDEN_SOURCES or text.startswith("/truth") or "ground_truth" in text


def _box_from_perception(item):
    aabb = item.get("aabb")
    if aabb is not None:
        lo, hi = aabb
        if len(lo) != 3 or len(hi) != 3:
            raise SceneError("aabb must be two xyz corners")
        size = tuple(float(hi[i]) - float(lo[i]) for i in range(3))
        center = tuple((float(lo[i]) + float(hi[i])) / 2 for i in range(3))
        if min(size) <= 0:
            raise SceneError("aabb has no volume")
        return Box(size, (*center, 1.0, 0.0, 0.0, 0.0), "world")
    obb = item.get("obb")
    if obb is not None:
        center = tuple(float(v) for v in obb["center"])
        size = tuple(float(v) for v in obb["size"])
        return Box(size, (*center, 1.0, 0.0, 0.0, 0.0), "world")
    if "size" in item and "centroid" in item:
        center = tuple(float(v) for v in item["centroid"])
        size = tuple(float(v) for v in item["size"])
        return Box(size, (*center, 1.0, 0.0, 0.0, 0.0), "world")
    raise SceneError("perception object has no aabb, obb, or size")


def kind_for_model(name):
    if name == "floor":
        return "floor"
    if name == "table":
        return "table"
    if name.startswith("bin_"):
        return "container"
    if name in {"base", "pedestal"}:
        return "base"
    return "stationary_obstacle"


def load_static_description(path):
    """Known static boxes from the workcell description.

    Dynamic models, including the cubes, are omitted. This reads the SDF as a
    design file. It does not subscribe to Gazebo poses.
    """
    root = ET.parse(path).getroot()
    objects = []
    for model in root.findall(".//model"):
        if (model.findtext("static") or "").strip() != "true":
            continue
        size_text = model.findtext("link/collision/geometry/box/size")
        pose_text = model.findtext("pose")
        if not size_text or not pose_text:
            continue
        name = model.get("name") or ""
        if name.startswith("cube_"):
            raise SceneError(f"static description tried to own dynamic model {name}")
        size = tuple(float(v) for v in size_text.split())
        pose = [float(v) for v in pose_text.split()]
        objects.append(SceneObject(
            collision_id=f"static:{name}",
            semantic_id=None,
            role="static",
            kind=kind_for_model(name),
            box=Box(size, (pose[0], pose[1], pose[2], 1.0, 0.0, 0.0, 0.0), "world"),
            source="workcell_sdf_description",
        ))
    return tuple(objects)


class PlanningSceneSynchronizer:
    """Live scene. Snapshots copy every collection; mutators replace records."""

    def __init__(self, clock=None, publisher=None):
        self.clock = clock or time.monotonic
        self._publisher = publisher
        self.revision = 0
        self.motion_allowed = True
        self.motion_block_reason = None
        self.mutations = 0
        self.rejected = []
        self._static = {}
        self._dynamic = {}
        self._attached = {}
        self._candidates = {}
        self._semantic = {}
        self._allowed = {_pair(*item): True for item in SRDF_ALLOWED}
        self._leases = {}
        self._occupancy = OccupancyRecord.not_read()
        self._publish_count = 0

    @property
    def publish_count(self):
        return self._publish_count

    def collision_id_for(self, semantic_id):
        row = self._semantic.get(semantic_id)
        return None if row is None else row[0]

    def add_static(self, obj):
        if obj.role != "static" or obj.kind not in STATIC_KINDS:
            raise SceneError("static geometry needs a static kind")
        if _source_forbidden(obj.source):
            raise SceneError("static geometry cannot come from simulator truth")
        self._static[obj.collision_id] = obj
        self._touch()

    def install_description(self, objects):
        for obj in objects:
            self.add_static(obj)

    def ingest_perception(self, state):
        """Update observed dynamic geometry from a PerceptionState-shaped value.

        `state` may be a dict or an object with `perceived_objects` / `objects`
        and `revision`. Ground-truth poses are rejected and not inserted.
        """
        objects = _perception_objects(state)
        accepted = []
        for item in objects:
            source = str(item.get("source") or "perception")
            if _source_forbidden(source):
                self.rejected.append({"id": item.get("id"), "source": source, "reason": "ground_truth"})
                continue
            semantic_id = str(item.get("id") or item.get("semantic_id") or "")
            if not semantic_id:
                self.rejected.append({"id": None, "source": source, "reason": "no semantic id"})
                continue
            try:
                box = _box_from_perception(item)
            except SceneError as exc:
                self.rejected.append({"id": semantic_id, "source": source, "reason": str(exc)})
                continue
            collision_id = self.collision_id_for(semantic_id) or f"col:{semantic_id}"
            forgotten = bool(self._semantic.get(semantic_id, (None, False))[1])
            if semantic_id in self._attached:
                self._semantic[semantic_id] = (collision_id, forgotten)
                accepted.append(collision_id)
                continue
            self._dynamic[semantic_id] = SceneObject(
                collision_id=collision_id, semantic_id=semantic_id, role="dynamic", kind="object",
                box=box, source=source, forgotten=forgotten,
            )
            self._semantic[semantic_id] = (collision_id, forgotten)
            accepted.append(collision_id)
        if accepted:
            self._touch()
        return tuple(accepted)

    def reset_semantics(self):
        """Drop per-episode forget markers while the last measured bodies stay in the scene."""
        self._semantic = {key: (value[0], False) for key, value in self._semantic.items()}
        for pool in (self._dynamic, self._attached, self._candidates):
            for key, obj in pool.items():
                if obj.forgotten:
                    pool[key] = replace(obj, forgotten=False)
        self._touch()

    def forget_semantic(self, semantic_id):
        """Drop the semantic id from the agent's object list. Collision stays."""
        if semantic_id not in self._semantic and semantic_id not in self._dynamic:
            raise SceneError(f"unknown semantic object {semantic_id}")
        collision_id, _forgotten = self._semantic.get(semantic_id, (f"col:{semantic_id}", False))
        self._semantic[semantic_id] = (collision_id, True)
        for pool in (self._dynamic, self._attached, self._candidates):
            if semantic_id in pool:
                pool[semantic_id] = replace(pool[semantic_id], forgotten=True)
        self._touch()

    def update_dynamic(self, semantic_id, box):
        current = self._dynamic.get(semantic_id)
        if current is None:
            raise SceneError(f"no dynamic object {semantic_id}")
        self._dynamic[semantic_id] = replace(current, box=box)
        self._touch()

    def remove_collision(self, collision_id, reason):
        if reason in {"forget", "forget_object", "plan_failed", "pass", "disable_collision"} or not reason:
            raise SceneError(f"refusing to remove {collision_id} for {reason!r}")
        if reason not in REMOVE_REASONS:
            raise SceneError(f"unknown remove reason {reason}")
        found = False
        for pool in (self._static, self._dynamic, self._attached, self._candidates):
            for key, obj in list(pool.items()):
                if obj.collision_id == collision_id or key == collision_id:
                    del pool[key]
                    found = True
        if not found:
            raise SceneError(f"unknown collision object {collision_id}")
        self._touch()

    def add_candidate(self, semantic_id, box):
        """Conservative gripper geometry. It is not a confirmed hold."""
        collision_id = self.collision_id_for(semantic_id) or f"col:{semantic_id}"
        self._candidates[semantic_id] = SceneObject(
            collision_id=collision_id, semantic_id=semantic_id, role="candidate", kind="object",
            box=box, source="grasp_candidate", forgotten=False, parent_link="tcp", confirmed=False,
        )
        self._semantic[semantic_id] = (collision_id, self._semantic.get(semantic_id, (None, False))[1])
        self._touch()
        return collision_id

    def confirm_attachment(self, semantic_id, box):
        """Move the body onto the gripper. The world copy is transferred, not discarded to pass a plan."""
        current = self._dynamic.get(semantic_id) or self._candidates.get(semantic_id) or self._attached.get(semantic_id)
        if current is None:
            raise SceneError(f"no geometry to attach for {semantic_id}")
        if not self.release_permissions("transfer_to_touch_links"):
            raise MotionBlocked(self.motion_block_reason)
        attached = replace(current, role="attached", confirmed=True, parent_link="tcp", box=box,
                           forgotten=current.forgotten)
        self._dynamic.pop(semantic_id, None)
        self._candidates.pop(semantic_id, None)
        self._attached[semantic_id] = attached
        self._semantic[semantic_id] = (attached.collision_id, attached.forgotten)
        self._touch()
        return attached

    def drop_attachment(self, semantic_id, world_box, reason):
        if reason not in {"grasp_lost", "release"}:
            raise SceneError(f"refusing to drop attachment for {reason}")
        current = self._attached.get(semantic_id)
        if current is None:
            return False
        self._attached.pop(semantic_id)
        self._dynamic[semantic_id] = replace(
            current, role="dynamic", confirmed=False, parent_link=None, box=world_box,
        )
        self._touch()
        return True

    def retire_candidate(self, semantic_id):
        if semantic_id not in self._candidates:
            return False
        if semantic_id not in self._dynamic and semantic_id not in self._attached:
            return False
        self._candidates.pop(semantic_id)
        self._touch()
        return True

    def observe_finger_permissions(self, object_id, values):
        """Read the real MoveIt ACM before taking a temporary lease."""
        for link, allowed in values:
            self._allowed[_pair(object_id, link)] = bool(allowed)

    def grant_fingers(self, object_id, episode_id, operation_id, deadline=None, links=PAD_LINKS):
        if not self.motion_allowed:
            raise MotionBlocked(self.motion_block_reason or "motion is blocked")
        if not str(object_id).startswith("col:") or not links or not set(links) <= set(PAD_LINKS):
            raise SceneError("only a perceived target and its distal pad contacts may be leased")
        if any(l.status != "restored" for l in self._leases.values()):
            raise SceneError("a grasp contact lease is already outstanding")
        original = tuple((link, self._allowed.get(_pair(object_id, link), False)) for link in links)
        for link, _previous in original:
            self._allowed[_pair(object_id, link)] = True
        lease = CollisionPermissionLease(
            lease_id=uuid.uuid4().hex[:12], object_id=str(object_id), finger_links=tuple(links),
            original=original, episode_id=str(episode_id), operation_id=str(operation_id),
            status="active", deadline=None if deadline is None else float(deadline),
        )
        self._leases[lease.lease_id] = lease
        if not self._commit():
            # A transport/readback error does not establish that ApplyPlanningScene
            # made no change. Roll back remotely too, or inhibit further motion.
            self._restore_record(lease, "uncertain_grant")
            raise SceneError("ACM publisher rejected the finger permission")
        self._touch()
        return lease

    def restore_lease(self, lease_id, reason):
        lease = self._leases.get(lease_id)
        if lease is None:
            self._block(f"unknown lease {lease_id} during {reason}")
            return False
        if lease.status == "retained":
            return True
        if lease.status == "restored":
            return True
        return self._restore_record(lease, reason)

    def restore_temporary(self, reason, keep_ids=()):
        kept = set(keep_ids)
        ok = True
        for lease in list(self._leases.values()):
            if lease.status in {"restored", "retained"}:
                continue
            if lease.object_id in kept:
                self._leases[lease.lease_id] = replace(lease, status="retained")
                continue
            ok = self._restore_record(lease, reason) and ok
        return ok

    def release_permissions(self, reason):
        """Restore every temporary finger permission, including one kept for a hold that has ended."""
        for lease_id, lease in list(self._leases.items()):
            if lease.status == "retained":
                self._leases[lease_id] = replace(lease, status="active")
        return self.restore_temporary(reason)

    def acm_tuple(self):
        return tuple(sorted((*pair, allowed) for pair, allowed in self._allowed.items()))

    def allowed(self, a, b):
        return bool(self._allowed.get(_pair(a, b), False))

    def set_occupancy(self, frame, resolution_m, data, stamp_ns=None):
        """Record a measured octomap. This does not delete explicit objects or clear the map."""
        raw = bytes(data or b"")
        cells = len(raw) > 0
        self._occupancy = OccupancyRecord(
            representation="octomap",
            frame=None if frame is None else str(frame),
            resolution_m=None if resolution_m is None else float(resolution_m),
            byte_length=len(raw),
            stamp_ns=None if stamp_ns is None else int(stamp_ns),
            digest=hashlib.sha256(raw).hexdigest() if raw else None,
            source="planning_scene.world.octomap",
            cells_present=cells,
        )
        self._touch()
        return self._occupancy

    def snapshot(self):
        return PlanningSceneSnapshot(
            revision=self.revision,
            static_geometry=tuple(self._static.values()),
            observed_dynamic_geometry=tuple(self._dynamic.values()),
            attached_objects=tuple(self._attached.values()),
            candidate_objects=tuple(self._candidates.values()),
            acm=self.acm_tuple(),
            occupancy=self._occupancy,
            source="synchronizer",
            snapshot_time=float(self.clock()),
            semantic_index=tuple(sorted((key, value[0], value[1]) for key, value in self._semantic.items())),
            motion_allowed=self.motion_allowed,
            motion_block_reason=self.motion_block_reason,
        )

    def leases(self):
        return tuple(self._leases.values())

    def _retain_leases(self, object_id):
        for lease in list(self._leases.values()):
            if lease.object_id == object_id and lease.status == "active":
                self._leases[lease.lease_id] = replace(lease, status="retained")

    def _restore_record(self, lease, reason):
        previous = dict(self._allowed)
        try:
            for link, original in lease.original:
                self._allowed[_pair(lease.object_id, link)] = bool(original)
            if not self._commit():
                raise SceneError("publisher rejected ACM restore")
            for link, original in lease.original:
                if self.allowed(lease.object_id, link) != bool(original):
                    raise SceneError("ACM readback does not match the saved permission")
        except Exception as exc:
            self._allowed = previous
            self._leases[lease.lease_id] = replace(lease, status="restore_failed")
            self._block(f"ACM restore failed after {reason}: {exc}")
            return False
        self._leases[lease.lease_id] = replace(lease, status="restored")
        self._touch()
        return True

    def _commit(self):
        if self._publisher is None:
            return True
        self._publish_count += 1
        try:
            return bool(self._publisher(self.acm_tuple()))
        except Exception:
            return False

    def _block(self, reason):
        self.motion_allowed = False
        self.motion_block_reason = str(reason)

    def _touch(self):
        self.revision += 1
        self.mutations += 1


def _perception_objects(state):
    if state is None:
        return []
    if isinstance(state, Mapping):
        objects = state.get("perceived_objects", state.get("objects", []))
    else:
        objects = getattr(state, "perceived_objects", None)
        if objects is None:
            objects = getattr(state, "objects", [])
    if isinstance(objects, Mapping):
        return list(objects.values())
    return list(objects or [])
