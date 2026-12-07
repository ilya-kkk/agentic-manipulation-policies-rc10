# Motion lifecycle wiring for server.py

## Зачем

`EpisodeManager`, классификация движения, подтверждение остановки и производные траектории уже реализованы в модулях агента 1. `server.py` принадлежит интегратору и в этой ветке не менялся. Пока патч не принят, HTTP-сервер продолжает прежнюю копию проверок: отказ ниже 2 мм, `activity=idle` сразу после stop, остановка только по размаху JointState.

## Что затронуто

- `src/amp_ros_bridge/amp_ros_bridge/server.py`
- после этого патча живой `tests/gate2_live.py`: ожидание PLAN-005 для 0.5 мм и 1 мм нужно заменить вместе с сервером, иначе живой прогон разойдётся с новым порогом

## Совместимость

- Имена полей ответа не меняются. `below_resolution` остаётся отказом, а не тихим hold.
- Порог исполнения сдвигается с 2 мм / 0.02 рад на 0.5 мм / 0.005 рад. Промежуток выше числового шума (0.1 мм / 0.001 рад) и ниже нового порога по-прежнему `below_resolution`.
- `POST /api/stop` по-прежнему оставляет эпизод `RUNNING`, если остановка подтверждена. `cancelled` в ответе остаётся только ack отмены. `motion_stopped` становится результатом `confirm_stop`.
- `activity` становится `idle` только после подтверждения. До этого значение `stopping`, чтобы ожидание idle не считало неподтверждённый stop успехом.
- Числовой статус контроллера читается из `robot._goals.last_terminal_status`. Это поле уже пишет `GoalTracker` в этой ветке. Подстрока `status 5` не используется.

## Тест

Библиотека покрыта и проходит без этого патча:

- `tests/motion/test_preflight.py`
- `tests/motion/test_lifecycle.py`
- `tests/motion/test_goal.py`
- `tests/motion/test_paths.py`

Патч нужен, чтобы тот же контракт вызывался из HTTP. Отдельный тест, который падает на текущем `server.py`, здесь не запускался: модуль тянет MoveIt и живой узел.

## Патч

`patch -p1 --dry-run` против текущего `server.py` этой ветки проходит. Файл в ветке не изменён.

```diff
--- a/src/amp_ros_bridge/amp_ros_bridge/server.py
+++ b/src/amp_ros_bridge/amp_ros_bridge/server.py
@@ -31,8 +31,9 @@
 
 from rc10_examples.client import ARM, FINGERS, MotionResult, RC10
 
-from .cartesian import gripper_bit, gripper_changes, gripper_track, motion_slices, request_key, sample_path, slice_samples
+from .cartesian import gripper_bit, gripper_changes, gripper_track, motion_slices, point_derivatives, request_key, sample_path, slice_samples
 from .episode import EpisodeManager, LifecycleError, arm_drift
+from .motion import activity_after_stop, below_resolution_message, classify_motion, confirm_stop
 from .plans import CONSUMED, CANCELLED, FAILED, INVALIDATED, PlanRecord, PlanRegistry
 from builtin_interfaces.msg import Duration
 from trajectory_msgs.msg import JointTrajectoryPoint
@@ -739,32 +740,34 @@
         return moved, turned
 
     def _motion_class(self, start_pose, waypoints, planned):
-        """move, too_small, or hold. A non-zero request below 2 mm is a refusal, not a hold."""
+        """move, too_small, or hold. too_small is below_resolution, not a hold."""
         moved, turned = self._departure(start_pose, waypoints, planned)
-        if moved >= 0.002 or turned >= 0.02:
-            return "move"
-        if moved > 1e-4 or turned > 1e-3:
-            return "too_small"
-        return "hold"
+        return classify_motion(moved, turned)
 
     def _arm_drift(self, expected, joint_state):
         positions = dict(zip(joint_state.name, joint_state.position))
         return arm_drift(expected, positions, ARM)
 
     def _joints_settled(self):
-        """True when fresh arm samples stay within 0.004 rad for about a second."""
+        """Five arm samples, 0.12 s apart, confirmed only by confirm_stop. Tolerance stays 0.004 rad."""
         seen = []
+        times = []
         deadline = time.monotonic() + 2.5
         while time.monotonic() < deadline and len(seen) < 5:
             try:
-                seen.append(self.q()[0])
+                q, _positions = self.q()
             except Exception:
-                return False
-            time.sleep(0.12)
-        if len(seen) < 5:
-            return False
-        span = max(max(abs(a - b) for a, b in zip(seen[0], row)) for row in seen[1:])
-        return span < 0.004
+                break
+            seen.append({"position": {name: float(value) for name, value in zip(ARM, q)}})
+            times.append(time.monotonic())
+            if len(seen) < 5:
+                time.sleep(0.12)
+        goals = self.robot._goals
+        return confirm_stop(
+            terminal_status=goals.last_terminal_status,
+            samples=seen, sample_times=times, now=time.monotonic(),
+            goal_dispatched=goals.goal_dispatched, arm=ARM,
+        )["confirmed"]
 
     def _phase_gate(self, label):
         path = Path("/tmp/rc10-phase-gate")
@@ -785,10 +788,14 @@
         trajectory = RobotTrajectory()
         path = trajectory.joint_trajectory
         path.joint_names = list(ARM)
-        for stamp, row in zip(times, rows):
+        velocity, acceleration = point_derivatives(times, rows)
+        for index, (stamp, row) in enumerate(zip(times, rows)):
             sec, ns = divmod(int(round(float(stamp) * 1e9)), 10**9)
-            path.points.append(JointTrajectoryPoint(positions=np.asarray(row, float).tolist(),
-                                                   time_from_start=Duration(sec=int(sec), nanosec=int(ns))))
+            path.points.append(JointTrajectoryPoint(
+                positions=np.asarray(row, float).tolist(),
+                velocities=np.asarray(velocity[index], float).tolist(),
+                accelerations=np.asarray(acceleration[index], float).tolist(),
+                time_from_start=Duration(sec=int(sec), nanosec=int(ns))))
         plan = Plan(serialize_message(trajectory), time.monotonic(), tuple(positions.items()), scene)
         return plan, trajectory
 
@@ -816,7 +823,7 @@
         if self.mode == "over":
             raise RuntimeError("the episode is over")
         try:
-            self.episodes.operation("preview")
+            operation = self.episodes.operation("preview")
         except LifecycleError as exc:
             raise RuntimeError(str(exc)) from exc
         state = self.robot.get_robot_state()
@@ -875,7 +882,7 @@
             if motion == "too_small":
                 return self._refuse(
                     "below_resolution",
-                    "requested motion is below 2 mm or 0.02 rad and was not executed",
+                    below_resolution_message(),
                     q_now)
             grips = bool(gripper_changes(cmd, waypoints))
             departs = motion == "move"
@@ -886,6 +893,8 @@
                 phases = [("hold", duration)] if duration >= 0.05 else []
             if not phases:
                 raise ValueError("trajectory has no motion")
+            if not self.episodes.current(operation):
+                raise RuntimeError("cancelled during planning")
             stationary = motion == "hold"
             times, qs, samples = self._path_report(times, qs)
             plan_id = uuid.uuid4().hex[:12]
@@ -954,7 +963,7 @@
         """
         waypoints = waypoints or []
         try:
-            self.episodes.operation("execute")
+            operation = self.episodes.operation("execute")
         except LifecycleError as exc:
             raise RuntimeError(str(exc)) from exc
         if not plan_id:
@@ -992,6 +1001,8 @@
             if self.motion_epoch != epoch or self.mode == "over":
                 raise RuntimeError("cancelled" if self.motion_epoch != epoch else "the episode is over")
             for index, phase in enumerate(entry.execution_phases):
+                if not self.episodes.current(operation):
+                    raise RuntimeError("cancelled")
                 if self.motion_epoch != epoch:
                     raise RuntimeError("cancelled")
                 if self.mode == "over":
@@ -1106,6 +1117,8 @@
                 self._allow_nearest_fingers(True)
             plan = self.robot.plan_joints(dict.fromkeys(FINGERS, target))
             self._charge_plan(plan)
+            if not self.episodes.control_allowed():
+                raise RuntimeError("cancelled")
             self.gripper_command = float(closed)
             self.robot.execute_plan(plan)
             if closed:
@@ -1139,6 +1152,8 @@
         try:
             plan = self.robot.plan_joints(dict(zip(ARM, self.ready)))
             self._charge_plan(plan)
+            if not self.episodes.control_allowed():
+                raise RuntimeError("cancelled")
             self._remember("home", plan, self.ready, None)
             self.robot.execute_plan(plan)
             if gripper_bit(self.gripper_command, 0) != 0:
@@ -1164,7 +1179,7 @@
             self.episodes.resolve_cancel(False)
             self.mode = "over"
             status = "STOP_UNCONFIRMED"
-        self.activity = "idle"
+        self.activity = activity_after_stop(settled)
         self.last = {"kind": "stop", "status": "stopped", "n_steps": 0,
                      "message": "cancel requested" if cancelled or settled else "stop unconfirmed"}
         return {"ok": settled, "cancelled": bool(cancelled), "motion_stopped": settled,
@@ -1184,7 +1199,7 @@
         settled = self._joints_settled()
         final = self.episodes.resolve_cancel(settled)
         self.mode = "over"
-        self.activity = "idle"
+        self.activity = activity_after_stop(settled)
         self.last_preview = None
         message = "episode cancelled" if final == "CANCELLED" else "stop unconfirmed"
         self.last = {"kind": "cancel", "status": final, "n_steps": 0, "message": message}
@@ -1598,7 +1613,7 @@
             b.motions = 0
             b.registry.invalidate_all()
             try:
-                b.episodes.open(b.episode_token)
+                b.episodes.open(b.episode_token, timeout_s=b.episode_timeout)
             except LifecycleError as exc:
                 raise RuntimeError(str(exc)) from exc
             b.robot._cancel_flag.clear()
```

Вместе с порогом 0.5 мм в `tests/gate2_live.py` функция `small_motions` должна ожидать preview для 0.5 мм и 1 мм и отказ `below_resolution` для 0.2 мм. Старый лог `artifacts/gate-02/result.json` не переписывать. Производные в `_arm_plan` — конечные разности `point_derivatives`. Они не описывают интерполяцию JointTrajectoryController.
