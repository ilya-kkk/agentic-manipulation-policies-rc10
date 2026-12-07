"""Synchronous simulation client. Keep a single client for a plan/execute pair."""
import math
import time
from dataclasses import dataclass
from threading import Event, RLock, Thread

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message, deserialize_message
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.msg import (CollisionObject, Constraints, JointConstraint, PlanningScene,
                             RobotState, RobotTrajectory, AttachedCollisionObject)
from moveit_msgs.srv import (ApplyPlanningScene, GetMotionPlan, GetPlanningScene, GetPositionFK, GetPositionIK,
                             GetStateValidity)
from sensor_msgs.msg import Image, JointState, PointCloud2
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose

ARM = tuple(f'joint_{i}' for i in range(1, 7))
FINGERS = ('left_slide', 'right_slide')


class MotionResult(Exception):
    """Controller outcome. kind is succeeded, cancelled, aborted, rejected, timeout, or controller."""

    def __init__(self, kind, message, status=None, code=None):
        super().__init__(message)
        self.kind = kind
        self.status = status
        self.code = code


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


def wait(future, timeout):
    event = Event()
    future.add_done_callback(lambda _: event.set())
    if not event.wait(timeout):
        raise TimeoutError('ROS response timeout')
    return future.result()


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
        self.active = None
        self.pending_future = None
        self.goal_state = 'NO_GOAL'
        self._cancel_flag = Event()
        # HTTP handlers call into this node from many threads. rclpy's executor
        # is not safe for overlapping call_async, so every outside call queues.
        self.guard = RLock()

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
        if not self._joints_ready.wait(2.0) or self._latest_joints is None:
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
        elif names == set(FINGERS):
            group = 'gripper'
        else:
            raise ValueError('Provide all six arm joints or both finger joints')
        if not all(math.isfinite(v) for v in joints.values()):
            raise ValueError('Non-finite target')
        goals = [JointConstraint(joint_name=k, position=float(v), tolerance_above=.0001,
                                 tolerance_below=.0001, weight=1.) for k,v in joints.items()]
        return self._plan(group, Constraints(joint_constraints=goals), planner)

    def _scene_key(self):
        """Identity of collision objects and the allowed-collision matrix.

        Message stamps and the live pose of an attached object change while the
        arm is moving, so they are not part of the key. A new, removed, or
        resized object still invalidates a plan. The octomap is enforced later
        by validate_path.
        """
        req = GetPlanningScene.Request()
        req.components.components = 4 | 16 | 128 | 256
        scene = self.call(GetPlanningScene,'/get_planning_scene',req).scene

        def pose_key(pose):
            position, orientation = pose.position, pose.orientation
            return (round(position.x, 3), round(position.y, 3), round(position.z, 3),
                    round(orientation.x, 3), round(orientation.y, 3),
                    round(orientation.z, 3), round(orientation.w, 3))

        world = tuple(sorted(
            (obj.id, obj.operation,
             tuple(round(value, 4) for prim in obj.primitives for value in prim.dimensions),
             tuple(pose_key(pose) for pose in obj.primitive_poses))
            for obj in scene.world.collision_objects))
        attached = tuple(sorted(
            (item.object.id, item.link_name, tuple(item.touch_links),
             tuple(round(value, 4) for prim in item.object.primitives for value in prim.dimensions))
            for item in scene.robot_state.attached_collision_objects))
        matrix = scene.allowed_collision_matrix
        allowed = (tuple(matrix.entry_names),
                   tuple(tuple(bool(flag) for flag in row.enabled) for row in matrix.entry_values))
        padding = tuple(sorted((item.link_name, round(item.padding, 4)) for item in scene.link_padding))
        scale = tuple(sorted((item.link_name, round(item.scale, 4)) for item in scene.link_scale))
        return (world, attached, allowed, padding, scale)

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
                if not self.validity(state).valid:
                    raise ValueError('Collision on planned trajectory')
                count += 1
            previous = list(pt.positions)
        return count

    def _deadline(self, plan):
        return plan.created + 30. if plan.expires is None else plan.expires

    def _require_fresh(self, plan, joint_state):
        current = self._scene_key()
        if current != plan.scene:
            names = ('world', 'attached', 'allowed', 'padding', 'scale')
            changed = [names[i] for i, (left, right) in enumerate(zip(current, plan.scene)) if left != right]
            raise ValueError('Scene changed since planning: ' + ','.join(changed))
        if not self._same_start(plan.start, joint_state):
            positions = dict(zip(joint_state.name, joint_state.position))
            drift = {name: positions[name] - value for name, value in plan.start if name in positions}
            worst = max(drift, key=lambda name: abs(drift[name]))
            raise ValueError(f'Robot state changed since planning: {worst} {drift[worst]:+.5f}')

    def execute_plan(self, plan):
        with self.guard:
            if plan is not self.pending or plan is None or time.monotonic() > self._deadline(plan):
                raise ValueError('Unknown, consumed or expired plan')
            self.pending = None
            trajectory = deserialize_message(plan.payload, RobotTrajectory)
            path = trajectory.joint_trajectory
            state = self.get_robot_state()
            js = state.joint_state
            if not path.points or any(abs(js.position[js.name.index(n)]-p)>.01 for n,p in
                                      zip(path.joint_names,path.points[0].positions)):
                raise ValueError('Start state has changed')
            self._require_fresh(plan, js)
            self.validate_path(trajectory, state)
            if time.monotonic() > self._deadline(plan):
                raise ValueError('Plan expired before dispatch')
            self._require_fresh(plan, self.get_robot_state().joint_state)
            action = self.actions['arm' if set(path.joint_names)==set(ARM) else 'gripper']
            if not action.wait_for_server(timeout_sec=5):
                raise TimeoutError('Trajectory controller unavailable')
            if self._cancel_flag.is_set():
                raise MotionResult('cancelled', 'cancelled before dispatch')
            self._record_goal(path)
            self.goal_state = 'PENDING_GOAL'
            future = action.send_goal_async(FollowJointTrajectory.Goal(trajectory=path))
            self.pending_future = future
        handle = wait(future, 5)
        with self.guard:
            self.pending_future = None
            self.active = handle
            self.goal_state = 'ACTIVE_GOAL'
            late_cancel = self._cancel_flag.is_set()
        if not handle.accepted:
            with self.guard:
                self.active = None
                self.goal_state = 'NO_GOAL'
            raise MotionResult('rejected', 'Execution rejected')
        if late_cancel:
            wait(handle.cancel_goal_async(), 5)
            response = wait(handle.get_result_async(), 15)
            with self.guard:
                self.active = None
                self.goal_state = 'TERMINAL'
            raise MotionResult('cancelled', 'cancelled after the goal was accepted',
                               getattr(response, 'status', None),
                               getattr(getattr(response, 'result', None), 'error_code', None))
        try:
            response = wait(handle.get_result_async(), 90)
        except TimeoutError:
            self.cancel()
            raise MotionResult('timeout', 'controller result timeout') from None
        finally:
            with self.guard:
                self.active = None
                if self.goal_state == 'ACTIVE_GOAL':
                    self.goal_state = 'NO_GOAL'
        code = getattr(getattr(response, 'result', None), 'error_code', None)
        if response.status == 4 and code == 0:
            return
        kind = {5: 'cancelled', 6: 'aborted'}.get(response.status, 'controller')
        raise MotionResult(kind, f'Controller status {response.status}, code {code}', response.status, code)

    def _record_goal(self, path):
        """Append the trajectory actually handed to the controller."""
        import json
        row = {
            "names": list(path.joint_names),
            "positions": [[float(v) for v in pt.positions] for pt in path.points],
            "times": [pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9 for pt in path.points],
        }
        with open("/tmp/rc10-controller-goals.jsonl", "a") as handle:
            handle.write(json.dumps(row) + "\n")

    def cancel(self):
        """Ask the controller to drop the current goal, including one whose handle has not arrived."""
        self._cancel_flag.set()
        with self.guard:
            handle = self.active
        if handle is None:
            return False
        try:
            ack = wait(handle.cancel_goal_async(), 5)
        except TimeoutError:
            return False
        return bool(getattr(ack, 'goals_canceling', None) or getattr(ack, 'return_code', 1) == 0)

    def open_gripper(self):
        self.execute_plan(self.plan_joints(dict.fromkeys(FINGERS,.036)))

    def close_gripper(self, position=.0):
        self.execute_plan(self.plan_joints(dict.fromkeys(FINGERS,position)))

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
                    touch_links=['tcp','tool0','left_finger','right_finger'])])

    def detach(self, name):
        self.apply(attached=[AttachedCollisionObject(link_name='tcp', object=CollisionObject(
            id=name, operation=CollisionObject.REMOVE))])
