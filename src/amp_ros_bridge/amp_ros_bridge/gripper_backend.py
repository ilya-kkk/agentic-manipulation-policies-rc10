"""Internal gripper contract. The agent API does not grow a pick tool from this.

`SimGripperBackend` remembers force, speed, and the master-joint command. Gazebo
still closes through the position trajectory of `pgc_finger`; the mimic joint is
not given its own command. `set_force` does not raise the URDF effort limit above
the catalog maximum, and it does not pretend a contact happened.
"""

from __future__ import annotations

from .gripper_model import (
    DEFAULT_FORCE_N,
    FINGER_CLOSED,
    FINGER_OPEN,
    FINGER_VELOCITY_M_S,
    GRIP_FORCE_MAX_N,
    GRIP_FORCE_MIN_N,
)


class GripperFault(RuntimeError):
    pass


class SimGripperBackend:
    def __init__(self):
        self.ready = False
        self.commanded_joint = FINGER_OPEN
        self.force_n = DEFAULT_FORCE_N
        self.speed_m_s = FINGER_VELOCITY_M_S
        self.measured_joint = None
        self.mimic_joint = None
        self.effort_n = None
        self.grasp_state = "UNKNOWN"
        self.fault = None
        self.cancelled = False

    def initialize(self):
        self.ready = True
        self.fault = None
        self.cancelled = False
        return self.view()

    def set_position(self, joint_m):
        self._require_ready()
        value = float(joint_m)
        if value < FINGER_CLOSED or value > FINGER_OPEN:
            raise GripperFault(f"finger position {value} is outside 0 .. {FINGER_OPEN} m")
        self.commanded_joint = value
        self.cancelled = False
        return value

    def set_force(self, force_n):
        self._require_ready()
        value = float(force_n)
        if value < GRIP_FORCE_MIN_N or value > GRIP_FORCE_MAX_N:
            raise GripperFault(f"grip force {value} N is outside {GRIP_FORCE_MIN_N} .. {GRIP_FORCE_MAX_N}")
        self.force_n = value
        return value

    def set_speed(self, speed_m_s):
        self._require_ready()
        value = float(speed_m_s)
        if value <= 0.0 or value > FINGER_VELOCITY_M_S + 1e-9:
            raise GripperFault(f"finger speed {value} m/s is outside (0, {FINGER_VELOCITY_M_S}]")
        self.speed_m_s = value
        return value

    def read_position(self):
        return self.measured_joint

    def read_grasp_state(self):
        return self.grasp_state

    def read_fault_state(self):
        return self.fault

    def cancel(self):
        self.cancelled = True
        return self.view()

    def observe(self, master_m, mimic_m, effort_n, grasp_state):
        self.measured_joint = None if master_m is None else float(master_m)
        self.mimic_joint = None if mimic_m is None else float(mimic_m)
        self.effort_n = effort_n
        self.grasp_state = str(grasp_state)
        return self.view()

    def fail(self, reason):
        self.fault = str(reason)
        self.grasp_state = "ERROR"
        return self.view()

    def view(self):
        return {
            "ready": self.ready,
            "commanded_joint_m": self.commanded_joint,
            "force_n": self.force_n,
            "speed_m_s": self.speed_m_s,
            "measured_joint_m": self.measured_joint,
            "mimic_joint_m": self.mimic_joint,
            "effort_n": self.effort_n,
            "grasp_state": self.grasp_state,
            "fault": self.fault,
            "cancelled": self.cancelled,
            "backend": "sim",
        }

    def _require_ready(self):
        if not self.ready:
            raise GripperFault("gripper backend is not initialized")
