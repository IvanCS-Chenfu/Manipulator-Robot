"""Control computed-torque con realimentación PD y modelo dinámico URDF."""

from __future__ import annotations

import csv
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64MultiArray, String
from trajectory_msgs.msg import JointTrajectory

from manipulator_core.dynamics import RigidBodyDynamics
from manipulator_core.pinocchio_dynamics import PinocchioRigidBodyDynamics


class JointTorqueController(Node):
    def __init__(self) -> None:
        super().__init__("joint_torque_controller")
        self.declare_parameter("robot", "ur5e")
        self.declare_parameter("dynamics_backend", "own")
        self.declare_parameter("robot_description", "")
        self.declare_parameter("base_link", "")
        self.declare_parameter("tip_link", "")
        self.declare_parameter("joint_names", [""])
        self.declare_parameter("joint_types", [""])
        self.declare_parameter("gazebo_effort_signs", [0.0])
        self.declare_parameter("effort_limits", [1.0])
        self.declare_parameter("kp", [1.0])
        self.declare_parameter("kd", [1.0])
        self.declare_parameter("gravity_base", [0.0, 0.0, -9.81])
        self.declare_parameter("joint_state_topic", "/joint_states")
        self.declare_parameter("reference_topic", "/manipulator/trajectory/reference")
        self.declare_parameter("effort_topic", "/manipulator/trajectory/effort")
        self.declare_parameter("stop_topic", "/manipulator/trajectory/stop")
        self.declare_parameter("status_topic", "/manipulator/trajectory/status")
        self.declare_parameter("log_file", "/tmp/manipulator_robot/joint_trajectory.csv")
        self.declare_parameter("control_period", 0.005)
        self.declare_parameter("state_timeout", 0.15)
        self.declare_parameter("reference_timeout", 0.15)
        self.declare_parameter("post_trajectory_log_seconds", 2.0)

        robot_description = str(self.get_parameter("robot_description").value)
        base_link = str(self.get_parameter("base_link").value)
        tip_link = str(self.get_parameter("tip_link").value)
        if not robot_description or not base_link or not tip_link:
            raise RuntimeError("Se requieren robot_description, base_link y tip_link")
        self.dynamics_backend = str(self.get_parameter("dynamics_backend").value)
        backend_types = {
            "own": RigidBodyDynamics,
            "pinocchio": PinocchioRigidBodyDynamics,
        }
        if self.dynamics_backend not in backend_types:
            raise ValueError("dynamics_backend debe ser 'own' o 'pinocchio'")
        self.model = backend_types[self.dynamics_backend](robot_description, base_link, tip_link)
        self.joint_names = tuple(str(v) for v in self.get_parameter("joint_names").value)
        self.joint_types = tuple(str(v) for v in self.get_parameter("joint_types").value)
        if tuple(self.model.joint_names) != self.joint_names:
            raise RuntimeError("joint_names no coincide con el orden de la cadena dinámica del URDF")
        self.dof = len(self.joint_names)
        self.signs = self._vector_parameter("gazebo_effort_signs", self.dof)
        self.effort_limits = self._vector_parameter("effort_limits", self.dof)
        self.kp = self._vector_parameter("kp", self.dof)
        self.kd = self._vector_parameter("kd", self.dof)
        self.gravity = tuple(float(v) for v in self.get_parameter("gravity_base").value)
        if len(self.gravity) != 3 or not all(math.isfinite(v) for v in self.gravity):
            raise ValueError("gravity_base debe tener tres valores finitos")
        if len(self.joint_types) != self.dof:
            raise ValueError("joint_types debe contener un elemento por joint")

        self.positions: dict[str, float] = {}
        self.velocities: dict[str, float] = {}
        self.state_stamp = None
        self.state_source_stamp = None
        self.last_state_receive_wall = None
        self.state_interval_s = -1.0
        self.reference_position = None
        self.reference_velocity = None
        self.reference_acceleration = None
        self.reference_stamp = None
        self.last_reference_receive_wall = None
        self.reference_interval_s = -1.0
        self.ignore_references_before = None
        self.hold_position = None
        self.log_until_wall = None
        self.last_control_wall = None
        self.control_interval_s = -1.0
        self.inverse_dynamics_ms = -1.0
        self.inverse_dynamics_cpu_ms = -1.0
        self.last_state_warning = 0.0
        self.last_reference_warning = 0.0
        self.log_rows = 0

        self.effort_publisher = self.create_publisher(
            Float64MultiArray, str(self.get_parameter("effort_topic").value), 10)
        self.state_subscription = self.create_subscription(
            JointState, str(self.get_parameter("joint_state_topic").value),
            self._on_state, 1)
        self.reference_subscription = self.create_subscription(
            JointTrajectory, str(self.get_parameter("reference_topic").value),
            self._on_reference, 1)
        self.stop_subscription = self.create_subscription(
            Empty, str(self.get_parameter("stop_topic").value), self._on_stop, 10)
        self.status_subscription = self.create_subscription(
            String, str(self.get_parameter("status_topic").value), self._on_status, 10)

        log_path = Path(str(self.get_parameter("log_file").value)).expanduser().resolve()
        log_path.parent.mkdir(parents=True, exist_ok=True)
        self.log_stream = log_path.open("w", newline="", encoding="utf-8")
        self.writer = csv.writer(self.log_stream)
        columns = ["time_wall_s", "mode", "dynamics_backend"]
        columns.extend(("state_age_s", "state_source_age_s", "state_interval_s",
                        "reference_age_s", "reference_interval_s", "control_interval_s",
                        "inverse_dynamics_ms", "inverse_dynamics_cpu_ms"))
        for prefix in ("q_ref", "dq_ref", "ddq_ref", "q", "dq", "error", "dq_error",
                       "qdd_cmd", "tau_model", "tau_gazebo", "effort_margin", "saturated"):
            columns.extend(f"{prefix}:{name}" for name in self.joint_names)
        self.writer.writerow(columns)
        self.log_stream.flush()

        period = float(self.get_parameter("control_period").value)
        if not math.isfinite(period) or period <= 0.0:
            raise ValueError("control_period debe ser positivo")
        # El lazo se mantiene activo aunque el reloj simulado esté pausado;
        # el estado y las referencias continúan usando ROS time.
        self.timer = self.create_timer(
            period, self._control_step, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(
            f"Control computed-torque listo para {self.get_parameter('robot').value} "
            f"con backend {self.dynamics_backend}: "
            f"{', '.join(self.joint_names)}; registro={log_path}")

    def _vector_parameter(self, name: str, expected: int) -> np.ndarray:
        values = np.asarray(self.get_parameter(name).value, dtype=float)
        if values.shape != (expected,) or not np.all(np.isfinite(values)):
            raise ValueError(f"{name} debe contener {expected} valores finitos")
        if name in {"gazebo_effort_signs"} and not np.all(np.isin(values, (-1.0, 1.0))):
            raise ValueError(f"{name} solo admite +1 o -1")
        if name in {"effort_limits", "kp", "kd"} and np.any(values <= 0.0):
            raise ValueError(f"{name} debe contener valores positivos")
        return values

    def _on_state(self, message: JointState) -> None:
        if (len(message.name) != len(message.position) or
                len(message.name) != len(message.velocity)):
            return
        if not all(math.isfinite(value) for value in (*message.position, *message.velocity)):
            return
        receive_wall = time.monotonic()
        if self.last_state_receive_wall is not None:
            self.state_interval_s = receive_wall - self.last_state_receive_wall
        self.last_state_receive_wall = receive_wall
        source_stamp = message.header.stamp
        self.state_source_stamp = (float(source_stamp.sec) + float(source_stamp.nanosec) * 1e-9
                                   if source_stamp.sec or source_stamp.nanosec else None)
        self.positions.update(dict(zip(message.name, message.position)))
        self.velocities.update(dict(zip(message.name, message.velocity)))
        if all(name in self.positions and name in self.velocities for name in self.joint_names):
            self.state_stamp = self.get_clock().now()
            if self.hold_position is None:
                self.hold_position = self._ordered(self.positions)

    def _on_reference(self, message: JointTrajectory) -> None:
        if not message.points or tuple(message.joint_names) != self.joint_names:
            return
        point = message.points[0]
        arrays = (point.positions, point.velocities, point.accelerations)
        if any(len(values) != self.dof for values in arrays):
            return
        if not all(math.isfinite(value) for values in arrays for value in values):
            return
        receive_wall = time.monotonic()
        if self.last_reference_receive_wall is not None:
            self.reference_interval_s = receive_wall - self.last_reference_receive_wall
        self.last_reference_receive_wall = receive_wall
        stamp = message.header.stamp
        reference_stamp = (float(stamp.sec) + float(stamp.nanosec) * 1e-9
                           if stamp.sec or stamp.nanosec else
                           self.get_clock().now().nanoseconds * 1e-9)
        if (self.ignore_references_before is not None and
                reference_stamp <= self.ignore_references_before):
            return
        if self.reference_stamp is not None and reference_stamp < self.reference_stamp:
            return
        self.reference_position = np.asarray(point.positions, dtype=float)
        self.reference_velocity = np.asarray(point.velocities, dtype=float)
        self.reference_acceleration = np.asarray(point.accelerations, dtype=float)
        self.reference_stamp = reference_stamp

    def _on_stop(self, _message: Empty) -> None:
        if self.state_stamp is not None:
            self.hold_position = self._ordered(self.positions)
        self.reference_position = None
        self.reference_velocity = None
        self.reference_acceleration = None
        self.reference_stamp = None
        self.ignore_references_before = self.get_clock().now().nanoseconds * 1e-9

    def _on_status(self, message: String) -> None:
        if message.data.startswith("Trayectoria en ejecución"):
            self.ignore_references_before = None
            self.log_until_wall = None
        elif message.data.startswith("Trayectoria completada"):
            if self.reference_position is not None:
                self.hold_position = self.reference_position.copy()
            self.reference_position = None
            self.reference_velocity = None
            self.reference_acceleration = None
            self.reference_stamp = None
            self.ignore_references_before = self.get_clock().now().nanoseconds * 1e-9
            duration = float(self.get_parameter("post_trajectory_log_seconds").value)
            self.log_until_wall = time.monotonic() + max(0.0, duration)
        elif message.data.startswith("Parada solicitada"):
            duration = float(self.get_parameter("post_trajectory_log_seconds").value)
            self.log_until_wall = time.monotonic() + max(0.0, duration)

    def _ordered(self, values: dict[str, float]) -> np.ndarray:
        return np.asarray([float(values[name]) for name in self.joint_names], dtype=float)

    def _publish_zero(self) -> None:
        message = Float64MultiArray()
        message.data = [0.0] * self.dof
        self.effort_publisher.publish(message)

    def _control_step(self) -> None:
        control_wall = time.monotonic()
        if self.last_control_wall is not None:
            self.control_interval_s = control_wall - self.last_control_wall
        self.last_control_wall = control_wall
        if self.state_stamp is None:
            return
        now = self.get_clock().now()
        state_age = (now - self.state_stamp).nanoseconds * 1e-9
        state_timeout = float(self.get_parameter("state_timeout").value)
        if state_age > state_timeout:
            if time.monotonic() - self.last_state_warning > 2.0:
                self.get_logger().warning("/joint_states desactualizado; se dejan de enviar esfuerzos")
                self.last_state_warning = time.monotonic()
            self._publish_zero()
            return

        q = self._ordered(self.positions)
        dq = self._ordered(self.velocities)
        reference_timeout = float(self.get_parameter("reference_timeout").value)
        reference_age = (float("inf") if self.reference_stamp is None else
                         now.nanoseconds * 1e-9 - self.reference_stamp)
        tracking = self.reference_position is not None and reference_age <= reference_timeout
        if tracking:
            q_ref = self.reference_position.copy()
            dq_ref = self.reference_velocity.copy()
            ddq_ref = self.reference_acceleration.copy()
        else:
            if self.reference_position is not None and time.monotonic() - self.last_reference_warning > 2.0:
                self.get_logger().warning("Referencia desactualizada; se mantiene la postura medida")
                self.last_reference_warning = time.monotonic()
            if self.hold_position is None:
                self.hold_position = q.copy()
            q_ref = self.hold_position.copy()
            dq_ref = np.zeros(self.dof)
            ddq_ref = np.zeros(self.dof)

        error = q_ref - q
        for index, joint_type in enumerate(self.joint_types):
            if joint_type == "continuous":
                error[index] = math.atan2(math.sin(error[index]), math.cos(error[index]))
        dq_error = dq_ref - dq
        qdd_cmd = ddq_ref + self.kp * error + self.kd * dq_error
        try:
            state = {name: float(value) for name, value in zip(self.joint_names, q)}
            velocity = {name: float(value) for name, value in zip(self.joint_names, dq)}
            acceleration = {name: float(value) for name, value in zip(self.joint_names, qdd_cmd)}
            dynamics_start = time.perf_counter()
            dynamics_cpu_start = time.process_time()
            tau_model = self.model.inverse_dynamics(
                state, velocity, acceleration, self.gravity)
            self.inverse_dynamics_ms = (time.perf_counter() - dynamics_start) * 1000.0
            self.inverse_dynamics_cpu_ms = (time.process_time() - dynamics_cpu_start) * 1000.0
        except (ValueError, KeyError, np.linalg.LinAlgError) as error:
            self.get_logger().error(f"Falló la dinámica inversa: {error}")
            self._publish_zero()
            return

        tau_model = np.asarray(tau_model, dtype=float)
        signed = tau_model * self.signs
        tau_gazebo = np.clip(signed, -self.effort_limits, self.effort_limits)
        effort_margin = self.effort_limits - np.abs(tau_gazebo)
        saturated = (np.abs(tau_gazebo - signed) > 1e-9).astype(float)
        command = Float64MultiArray()
        command.data = [float(value) for value in tau_gazebo]
        self.effort_publisher.publish(command)

        log_active = tracking or (self.log_until_wall is not None and
                                  time.monotonic() <= self.log_until_wall)
        if not log_active:
            return
        row = [f"{now.nanoseconds * 1e-9:.9f}",
               "seguimiento" if tracking else "sostén", self.dynamics_backend]
        state_source_age = (-1.0 if self.state_source_stamp is None else
                            now.nanoseconds * 1e-9 - self.state_source_stamp)
        diagnostic_values = (
            state_age,
            state_source_age,
            self.state_interval_s,
            (reference_age if math.isfinite(reference_age) else -1.0),
            self.reference_interval_s,
            self.control_interval_s,
            self.inverse_dynamics_ms,
            self.inverse_dynamics_cpu_ms,
        )
        row.extend(f"{float(value):.12g}" for value in diagnostic_values)
        for values in (q_ref, dq_ref, ddq_ref, q, dq, error, dq_error, qdd_cmd,
                       tau_model, tau_gazebo, effort_margin, saturated):
            row.extend(f"{float(value):.12g}" for value in values)
        self.writer.writerow(row)
        self.log_rows += 1
        if self.log_rows % 20 == 0:
            self.log_stream.flush()

    def destroy_node(self) -> None:
        if hasattr(self, "log_stream") and not self.log_stream.closed:
            self.log_stream.flush()
            self.log_stream.close()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = JointTorqueController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        if rclpy.ok():
            rclpy.shutdown()
