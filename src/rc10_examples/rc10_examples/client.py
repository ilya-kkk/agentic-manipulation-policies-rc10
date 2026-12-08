"""Synchronous simulation client. Keep a single client for a plan/execute pair."""
import math
import hashlib
import time
from dataclasses import dataclass, replace
from threading import Event, RLock, Thread

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message, deserialize_message
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from moveit_msgs.msg import (CollisionObject, Constraints, JointConstraint, PlanningScene, PlanningSceneComponents,
                             RobotState, RobotTrajectory, AttachedCollisionObject)
from moveit_msgs.srv import (ApplyPlanningScene, GetMotionPlan, GetPlanningScene, GetPositionFK, GetPositionIK,
                             GetStateValidity)
from sensor_msgs.msg import Image, JointState, PointCloud2
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose

ARM = tuple(f'joint_{i}' for i in range(1, 7))
# Names match amp_ros_bridge.gripper_model. The client does not import the bridge.
MASTER_JOINT = 'pgc_finger'
MIMIC_JOINT = 'pgc_finger_mimic'
FINGERS = (MASTER_JOINT, MIMIC_JOINT)
COMMAND_JOINTS = FINGERS
FINGER_OPEN = 0.025
SCENE_COMPONENTS = ('world', 'attached', 'allowed', 'padding', 'scale', 'octomap', 'frames')
OCTOMAP_INDEX = SCENE_COMPONENTS.index('octomap')
PRIVATE_VALIDATION_ATTEMPTS = 3


from .goals import (
    STATUS_ABORTED, STATUS_CANCELED, STATUS_SUCCEEDED, GoalTracker, MotionResult,
    controller_outcome, ensure_controller, trajectory_goal_record, wait,
)


@dataclass(frozen=True)
class Plan:
    payload: bytes
    created: float
    start: tuple
    scene: tuple
    # None keeps the historical 30 s window. A stored preview passes its original deadline
    # through unchanged; dispatch must not mint a fresh one.
    expires: float | None = None


def box(name, size, pose, frame='world'):
    obj = CollisionObject(id=name)
    obj.header.frame_id = frame
    obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size))]
    obj.primitive_poses = [pose]
    return obj


class RC10(Node):
    def __init__(self, use_sim_time=False):
        super().__init__('rc10_client')
        if use_sim_time:
            from rclpy.parameter import Parameter
            self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        # A lasting subscription. Opening and closing one per plan wedges the
        # executor once the dashboard and the agent call in together.
        self._latest_joints = None
        self._joints_ready = Event()
        self.create_subscription(JointState, '/joint_states', self._remember_joints, qos_profile_sensor_data)
        self.executor_thread = MultiThreadedExecutor()
        self.executor_thread.add_node(self)
        self.thread = Thread(target=self.executor_thread.spin, daemon=True)
        self.thread.start()
        self.service_clients = {}
        self.actions = {name: ActionClient(self, FollowJointTrajectory, f'/{name}_controller/follow_joint_trajectory')
                        for name in ('arm','gripper')}
        self.pending = None
        # HTTP handlers call into this node from many threads. rclpy's executor
        # is not safe for overlapping call_async, so every outside call queues.
        self.guard = RLock()
        self._goals = GoalTracker(self.guard)

    @property
    def active(self):
        return self._goals.active

    @property
    def pending_future(self):
        return self._goals.pending_future

    @property
    def goal_state(self):
        return self._goals.goal_state

    @property
    def _cancel_flag(self):
        return self._goals.cancel_flag

    def close(self):
        self.executor_thread.shutdown()
        self.thread.join()
        self.destroy_node()

    def call(self, kind, path, request):
        with self.guard:
            if path not in self.service_clients:
                self.service_clients[path] = self.create_client(kind, path)
            client = self.service_clients[path]
            if not client.wait_for_service(timeout_sec=30):
                raise TimeoutError(path)
            return wait(client.call_async(request), 30)

    def sample(self, kind, topic, timeout=10):
        with self.guard:
            received = []
            event = Event()
            def receive(msg):
                received.append(msg)
                event.set()
            sub = self.create_subscription(kind, topic, receive, qos_profile_sensor_data)
            try:
                if not event.wait(timeout):
                    raise TimeoutError(topic)
                return received[-1]
            finally:
                self.destroy_subscription(sub)

    def _remember_joints(self, msg):
        copied = JointState()
        copied.header = msg.header
        copied.name = list(msg.name)
        copied.position = list(msg.position)
        copied.velocity = list(msg.velocity)
        copied.effort = list(msg.effort)
        self._latest_joints = copied
        self._joints_ready.set()

    def get_robot_state(self):
        # A new node can take several seconds to discover /joint_states on the
        # shared DDS graph. This waits for the first real message; it does not
        # invent a pose.
        if not self._joints_ready.wait(15.0) or self._latest_joints is None:
            raise TimeoutError('/joint_states')
        src = self._latest_joints
        msg = JointState()
        msg.header = src.header
        msg.name = list(src.name)
        msg.position = list(src.position)
        msg.velocity = list(src.velocity)
        msg.effort = list(src.effort)
        return RobotState(joint_state=msg, is_diff=True)

    def get_rgb(self):
        return self.sample(Image, '/camera/color/image_raw')

    def get_depth(self):
        return self.sample(Image, '/camera/depth/image_raw')

    def get_pointcloud(self):
        return self.sample(PointCloud2, '/camera/points')

    def state(self, joints=None):
        state = self.get_robot_state()
        if joints:
            for name, value in joints.items():
                state.joint_state.position[state.joint_state.name.index(name)] = value
        return state

    def get_tcp_pose(self, joints=None):
        req = GetPositionFK.Request(robot_state=self.state(joints), fk_link_names=['tcp'])
        req.header.frame_id = 'world'
        result = self.call(GetPositionFK, '/compute_fk', req)
        self.success(result.error_code)
        return result.pose_stamped[0]

    def ik(self, pose, seed=None):
        req = GetPositionIK.Request()
        ik = req.ik_request
        ik.group_name, ik.ik_link_name, ik.pose_stamped = 'arm', 'tcp', pose
        ik.robot_state = self.state(seed)
        ik.avoid_collisions = True
        ik.timeout.sec = 1
        result = self.call(GetPositionIK, '/compute_ik', req)
        self.success(result.error_code)
        js = result.solution.joint_state
        return {name: js.position[js.name.index(name)] for name in ARM}

    @staticmethod
    def success(error):
        if error.val != 1:
            raise ValueError(f'MoveIt error {error.val}: {error.message}')

    def validity(self, state):
        return self.call(GetStateValidity, '/check_state_validity', GetStateValidity.Request(robot_state=state))

    def check_collision(self, joints=None):
        return not self.validity(self.state(joints)).valid

    def plan_pose(self, pose, planner='RRTConnect'):
        self.pending = None
        if planner == 'LIN':
            from moveit_msgs.msg import PositionConstraint, OrientationConstraint
            point = Pose(position=pose.pose.position)
            point.orientation.w = 1.0
            pc = PositionConstraint(header=pose.header, link_name='tcp', weight=1.)
            pc.constraint_region.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[.001])]
            pc.constraint_region.primitive_poses = [point]
            oc = OrientationConstraint(header=pose.header, link_name='tcp', orientation=pose.pose.orientation,
                                       absolute_x_axis_tolerance=.002, absolute_y_axis_tolerance=.002,
                                       absolute_z_axis_tolerance=.002, weight=1.)
            return self._plan('arm', Constraints(position_constraints=[pc], orientation_constraints=[oc]), planner)
        return self.plan_joints(self.ik(pose), planner)

    def plan_joints(self, joints, planner='RRTConnect'):
        self.pending = None
        names = set(joints)
        if names == set(ARM):
            group = 'arm'
        elif names == set(COMMAND_JOINTS):
            if abs(float(joints[MASTER_JOINT]) - float(joints[MIMIC_JOINT])) > 1e-9:
                raise ValueError('both physical PGC joints require the same command target')
            group = 'gripper'
        else:
            raise ValueError('Provide all six arm joints or both physical gripper joints')
        if not all(math.isfinite(v) for v in joints.values()):
            raise ValueError('Non-finite target')
        goals = [JointConstraint(joint_name=k, position=float(v), tolerance_above=.0001,
                                 tolerance_below=.0001, weight=1.) for k,v in joints.items()]
        return self._plan(group, Constraints(joint_constraints=goals), planner)

    def _scene_key(self):
        """Geometry identity, excluding message stamps and measured robot joints."""
        req = GetPlanningScene.Request()
        req.components.components = 4 | 16 | 32 | 64 | 128 | 256
        return self.scene_identity(self.call(GetPlanningScene,'/get_planning_scene',req).scene)

    def capture_collision_scene(self):
        mask = PlanningSceneComponents
        components = mask(components=(mask.SCENE_SETTINGS | mask.ROBOT_STATE | mask.ROBOT_STATE_ATTACHED_OBJECTS
                                      | mask.WORLD_OBJECT_GEOMETRY | mask.OCTOMAP | mask.TRANSFORMS
                                      | mask.ALLOWED_COLLISION_MATRIX | mask.LINK_PADDING_AND_SCALING))
        scene = self.call(GetPlanningScene, '/get_planning_scene', GetPlanningScene.Request(components=components)).scene
        if scene.is_diff:
            raise ValueError("incomplete collision snapshot")
        return scene

    @staticmethod
    def scene_identity(scene):

        def fields(value):
            # CDR alignment bytes are not canonical. Equal ROS messages can
            # serialize to different byte strings; compare their actual fields.
            if hasattr(value, "get_fields_and_field_types"):
                return tuple((k, fields(getattr(value, k))) for k in value.get_fields_and_field_types()
                             if k != "stamp")
            if hasattr(value, "tobytes"):
                return hashlib.sha256(value.tobytes()).hexdigest()
            if isinstance(value, (tuple, list)):
                return tuple(fields(v) for v in value)
            return value

        def digest(msg):
            return hashlib.sha256(repr(fields(msg)).encode()).hexdigest()

        world = tuple(sorted((obj.id, digest(obj)) for obj in scene.world.collision_objects))
        attached = tuple(sorted(
            (item.object.id, item.link_name, tuple(sorted(item.touch_links)), digest(item.object))
            for item in scene.robot_state.attached_collision_objects))
        matrix = scene.allowed_collision_matrix
        allowed = digest(matrix)
        padding = tuple(sorted((item.link_name, item.padding) for item in scene.link_padding))
        scale = tuple(sorted((item.link_name, item.scale) for item in scene.link_scale))
        occupancy = scene.world.octomap
        return (world, attached, allowed, padding, scale, digest(occupancy),
                tuple(sorted((t.child_frame_id, digest(t)) for t in scene.fixed_frame_transforms)))

    @staticmethod
    def _same_start(start, current):
        positions = dict(zip(current.name, current.position))
        # Fingers are prismatic metres. A few millimetres of contact compliance is
        # not a new command; an open/close goal moves them by about 16 mm.
        return all(abs(positions[name] - value) <= (.01 if name in ARM else .008)
                   for name, value in start)

    def _plan(self, group, constraints, planner):
        self.pending = None
        req = GetMotionPlan.Request()
        m = req.motion_plan_request
        m.group_name, m.planner_id = group, planner
        m.pipeline_id = 'pilz_industrial_motion_planner' if planner in ('PTP','LIN') else 'ompl'
        m.start_state = self.get_robot_state()
        # Gazebo occasionally reports a closed prismatic finger a few ulps
        # below zero. Normalize only that numerical boundary in the MoveIt
        # planning request; the measured JointState remains untouched.
        for index, name in enumerate(m.start_state.joint_state.name):
            value = m.start_state.joint_state.position[index]
            if name in FINGERS and -1e-8 < value < 0.0:
                m.start_state.joint_state.position[index] = 0.0
            elif name in FINGERS and FINGER_OPEN < value < FINGER_OPEN + 1e-8:
                m.start_state.joint_state.position[index] = FINGER_OPEN
        if planner in ('PTP', 'LIN'):
            deadline = time.monotonic() + 4
            while max(map(abs,m.start_state.joint_state.velocity),default=0.) > .002:
                if time.monotonic() > deadline:
                    raise ValueError('Pilz requires a stationary start')
                m.start_state = self.get_robot_state()
            m.start_state.joint_state.velocity = []
        m.num_planning_attempts, m.allowed_planning_time = 3, 4.
        m.max_velocity_scaling_factor, m.max_acceleration_scaling_factor = .85, .8
        m.goal_constraints = [constraints]
        scene = self._scene_key()
        res = self.call(GetMotionPlan, '/plan_kinematic_path', req).motion_plan_response
        self.success(res.error_code)
        js = m.start_state.joint_state
        self.pending = Plan(serialize_message(res.trajectory), time.monotonic(),tuple(zip(js.name,js.position)),scene)
        return self.pending

    def validate_path(self, trajectory, state, step=.025):
        """Check a trajectory without changing the caller's state, path, or planning scene."""
        state = deserialize_message(serialize_message(state), RobotState)
        trajectory = deserialize_message(serialize_message(trajectory), RobotTrajectory)
        js = state.joint_state
        path = trajectory.joint_trajectory
        indices = [js.name.index(n) for n in path.joint_names]
        previous = [js.position[i] for i in indices]
        count = 0
        for pt in path.points:
            steps = max(1, math.ceil(max(abs(a-b) for a,b in zip(pt.positions, previous))/step))
            for k in range(1, steps+1):
                for i,a,b in zip(indices,previous,pt.positions):
                    js.position[i] = a + (b-a)*k/steps
                result = self.validity(state)
                if not result.valid:
                    pairs = ', '.join(f'{c.contact_body_1}-{c.contact_body_2}' for c in result.contacts[:3])
                    raise ValueError('Collision on planned trajectory' + (f': {pairs}' if pairs else ''))
                count += 1
            previous = list(pt.positions)
        return count

    def _deadline(self, plan):
        return plan.created + 30. if plan.expires is None else plan.expires

    def _require_fresh(self, plan, joint_state, *, current=None, before_snapshot=False):
        current = self._scene_key() if current is None else current
        if current != plan.scene:
            changed = [name for name, left, right in zip(SCENE_COMPONENTS, current, plan.scene) if left != right]
            if not (before_snapshot and len(current) == len(plan.scene) == len(SCENE_COMPONENTS) and changed == ['octomap']):
                raise ValueError('Scene changed since planning: ' + ','.join(changed))
        if not self._same_start(plan.start, joint_state):
            positions = dict(zip(joint_state.name, joint_state.position))
            drift = {name: positions[name] - value for name, value in plan.start if name in positions}
            worst = max(drift, key=lambda name: abs(drift[name]))
            raise ValueError(f'Robot state changed since planning: {worst} {drift[worst]:+.5f}')

    def execute_plan(self, plan):
        return self._execute_plan(plan)

    def _execute_plan(self, plan, *, validate_snapshot=None, dispatch_guard=None,
                      goal_position_tolerance=None):
        """Only an internally supplied full-path validator enables an octomap recapture.

        Accept a new map *before* validating a frozen scene. An octomap-only
        revision during that check retries from another complete snapshot, up
        to a fixed limit. The saved trajectory is never rebuilt or changed.
        Callers without a snapshot validator retain the original strict gate.
        """
        with self.guard:
            if plan is not self.pending or plan is None or time.monotonic() > self._deadline(plan):
                raise ValueError('Unknown, consumed or expired plan')
            self.pending = None
            trajectory = deserialize_message(plan.payload, RobotTrajectory)
            path = trajectory.joint_trajectory
            state = self.get_robot_state()
            js = state.joint_state
            gripper_path = set(path.joint_names) == set(COMMAND_JOINTS)
            # The effort-only JTC adds trajectory effort to its PID output.
            # Do not let a position trajectory supply unbounded feedforward.
            if gripper_path and any(value != 0.0 for point in path.points for value in point.effort):
                raise ValueError('Gripper position trajectory must not supply effort feedforward')
            start_tolerance = .001 if gripper_path else .01
            def check_start(sample):
                if not path.points or any(
                        abs(sample.position[sample.name.index(n)]-p) > start_tolerance
                        for n,p in zip(path.joint_names,path.points[0].positions)):
                    raise ValueError('Start state has changed')
            check_start(js)
            if goal_position_tolerance is not None and (
                    not gripper_path or not math.isfinite(goal_position_tolerance)
                    or not 0 < goal_position_tolerance < FINGER_OPEN):
                raise ValueError('Invalid gripper goal position tolerance')
            self._require_fresh(plan, js, before_snapshot=validate_snapshot is not None)
            self.validate_path(trajectory, state)
            action = self.actions['arm' if set(path.joint_names)==set(ARM) else 'gripper']
            ensure_controller(action)
            checked = plan
            if validate_snapshot is not None:
                for attempt in range(PRIVATE_VALIDATION_ATTEMPTS):
                    # The identity comes from the same complete ROS reply as the
                    # geometry, not an earlier/later read of the planning scene.
                    scene = self.capture_collision_scene()
                    key = self.scene_identity(scene)
                    state = self.get_robot_state()
                    self._require_fresh(plan, state.joint_state, current=key, before_snapshot=True)
                    occupancy = scene.world.octomap.octomap
                    if key != plan.scene and (not len(occupancy.data) or occupancy.id != 'OcTree'
                                              or not math.isfinite(occupancy.resolution)
                                              or occupancy.resolution <= 0):
                        raise ValueError('missing or unsupported replacement octomap')
                    validate_snapshot(scene, deserialize_message(plan.payload, RobotTrajectory), state)

                    # This is the dispatch freshness read. Robot drift is fatal.
                    # Only an octomap revision can start another private check.
                    current_state = self.get_robot_state()
                    check_start(current_state.joint_state)
                    current = self._scene_key()
                    if dispatch_guard is not None:
                        dispatch_guard()
                    self._require_fresh(replace(plan, scene=current), current_state.joint_state,
                                        current=current)
                    if current == key:
                        checked = replace(plan, scene=key)
                        break
                    changed = [name for name, left, right in zip(SCENE_COMPONENTS, current, key)
                               if left != right]
                    octomap_only = (len(current) == len(key) == len(SCENE_COMPONENTS)
                                    and changed == ['octomap'])
                    if not octomap_only or attempt + 1 == PRIVATE_VALIDATION_ATTEMPTS:
                        raise ValueError('Scene changed since planning: ' + ','.join(changed))
            else:
                current_state = self.get_robot_state()
                check_start(current_state.joint_state)
                self._require_fresh(checked, current_state.joint_state)
            if time.monotonic() > self._deadline(plan):
                raise ValueError('Plan expired before dispatch')
            if dispatch_guard is not None:
                dispatch_guard()
            goal = FollowJointTrajectory.Goal(trajectory=path)
            if goal_position_tolerance is not None:
                goal.goal_tolerance = [JointTolerance(name=n, position=float(goal_position_tolerance))
                                       for n in path.joint_names]
            self._record_goal(path, goal=goal)
        # follow() waits. Holding guard across that wait would block cancel().
        self._goals.follow(lambda: action.send_goal_async(goal))
        if validate_snapshot is not None:
            return checked.scene != plan.scene

    def _record_goal(self, path, *, goal=None):
        """Append the outgoing action trajectory and explicit tolerances."""
        import json
        row = trajectory_goal_record(path)
        row["t"] = time.time()
        if goal is not None:
            row["goal_tolerance"] = [
                {"name": tolerance.name, "position": tolerance.position,
                 "velocity": tolerance.velocity, "acceleration": tolerance.acceleration}
                for tolerance in goal.goal_tolerance]
        with open("/tmp/rc10-controller-goals.jsonl", "a") as handle:
            handle.write(json.dumps(row) + "\n")

    def cancel(self):
        """Ask the controller to drop the current goal, including one whose handle has not arrived.

        The boolean is the cancel acknowledgement only. It does not mean the arm
        is still. The numeric result, when the controller produced one, is
        last_terminal_status on the goal tracker.
        """
        return self._goals.cancel()

    def open_gripper(self):
        self.execute_plan(self.plan_joints(dict.fromkeys(FINGERS, FINGER_OPEN)))

    def close_gripper(self, position=.0):
        self.execute_plan(self.plan_joints(dict.fromkeys(FINGERS, position)))

    def apply(self, objects=(), attached=()):
        diff = PlanningScene(is_diff=True)
        diff.robot_state.is_diff = True
        diff.world.collision_objects = list(objects)
        diff.robot_state.attached_collision_objects = list(attached)
        if not self.call(ApplyPlanningScene,'/apply_planning_scene',ApplyPlanningScene.Request(scene=diff)).success:
            raise RuntimeError('Planning scene update failed')

    def remove(self, name):
        self.apply([CollisionObject(id=name, operation=CollisionObject.REMOVE)])

    def attach(self, obj):
        self.apply(attached=[AttachedCollisionObject(link_name='tcp', object=obj,
                    touch_links=['left_finger_pad','right_finger_pad'])])

    def detach(self, name):
        self.apply(attached=[AttachedCollisionObject(link_name='tcp', object=CollisionObject(
            id=name, operation=CollisionObject.REMOVE))])
