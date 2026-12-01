"""Planifica referencias cartesianas discretas para el control computed-torque."""

from __future__ import annotations

import csv
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass
import math
from pathlib import Path
import threading
import time

import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64MultiArray, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from manipulator_core.inverse_kinematics import pose_error, rotation_log, solve_dls
from manipulator_core.jacobian import geometric_jacobian
from manipulator_core.urdf_graph import build_kinematic_graph, forward_kinematics


def pose_from_xyz_rpy(values: list[float] | tuple[float, ...]) -> np.ndarray:
    if len(values) != 6:
        raise ValueError("La pose debe contener x, y, z, roll, pitch, yaw")
    x, y, z, roll, pitch, yaw = map(float, values)
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    transform = np.eye(4)
    transform[:3, :3] = np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])
    transform[:3, 3] = [x, y, z]
    return transform


def xyz_rpy_from_pose(transform: np.ndarray) -> np.ndarray:
    rotation = transform[:3, :3]
    pitch = math.atan2(-rotation[2, 0], math.hypot(rotation[0, 0], rotation[1, 0]))
    if abs(math.cos(pitch)) > 1e-8:
        roll = math.atan2(rotation[2, 1], rotation[2, 2])
        yaw = math.atan2(rotation[1, 0], rotation[0, 0])
    else:
        roll = 0.0
        yaw = math.atan2(-rotation[0, 1], rotation[1, 1])
    return np.array([*transform[:3, 3], roll, pitch, yaw], dtype=float)


def rotation_exp(vector: np.ndarray) -> np.ndarray:
    angle = float(np.linalg.norm(vector))
    if angle < 1e-12:
        return np.eye(3)
    axis = vector / angle
    skew = np.array([
        [0.0, -axis[2], axis[1]],
        [axis[2], 0.0, -axis[0]],
        [-axis[1], axis[0], 0.0],
    ])
    return np.eye(3) + math.sin(angle) * skew + (1.0 - math.cos(angle)) * (skew @ skew)


def quintic_blend(u: float) -> tuple[float, float, float]:
    """Progreso, derivada y segunda derivada con reposo en ambos extremos."""
    u = min(1.0, max(0.0, float(u)))
    s = 10.0 * u**3 - 15.0 * u**4 + 6.0 * u**5
    ds = 30.0 * u**2 - 60.0 * u**3 + 30.0 * u**4
    dds = 60.0 * u - 180.0 * u**2 + 120.0 * u**3
    return s, ds, dds


def interpolate_pose(start: np.ndarray, goal: np.ndarray, u: float) -> np.ndarray:
    progress, _, _ = quintic_blend(u)
    result = np.eye(4)
    result[:3, 3] = start[:3, 3] + progress * (goal[:3, 3] - start[:3, 3])
    spatial_delta = rotation_log(goal[:3, :3] @ start[:3, :3].T)
    result[:3, :3] = rotation_exp(progress * spatial_delta) @ start[:3, :3]
    return result


def unwrap_joint_path(positions: np.ndarray, joint_types: tuple[str, ...]) -> np.ndarray:
    result = positions.copy()
    for column, joint_type in enumerate(joint_types):
        if joint_type == "continuous":
            for row in range(1, len(result)):
                delta = result[row, column] - result[row - 1, column]
                result[row, column] -= 2.0 * math.pi * round(delta / (2.0 * math.pi))
    return result


@dataclass(frozen=True)
class PlannedPath:
    duration: float
    waypoint_times: np.ndarray
    waypoint_positions: np.ndarray
    waypoint_velocities: np.ndarray
    waypoint_accelerations: np.ndarray
    control_times: np.ndarray
    control_positions: np.ndarray
    control_velocities: np.ndarray
    control_accelerations: np.ndarray
    minimum_singular_values: np.ndarray
    maximum_position_deviation: float
    maximum_orientation_deviation: float


def hermite_sample(
    time_s: float, times: np.ndarray, positions: np.ndarray,
    velocities: np.ndarray, accelerations: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, int]:
    if time_s >= times[-1]:
        return positions[-1].copy(), np.zeros(positions.shape[1]), np.zeros(positions.shape[1]), len(times) - 2
    index = max(0, min(len(times) - 2, int(np.searchsorted(times, time_s, side="right") - 1)))
    h = float(times[index + 1] - times[index])
    u = min(1.0, max(0.0, (time_s - times[index]) / h))
    q0, q1 = positions[index], positions[index + 1]
    v0, v1 = velocities[index], velocities[index + 1]
    a0, a1 = accelerations[index], accelerations[index + 1]
    c0 = q0
    c1 = h * v0
    c2 = 0.5 * h**2 * a0
    delta = q1 - (c0 + c1 + c2)
    velocity_delta = h * v1 - (c1 + 2.0 * c2)
    acceleration_delta = h**2 * a1 - 2.0 * c2
    c3 = 10.0 * delta - 4.0 * velocity_delta + 0.5 * acceleration_delta
    c4 = -15.0 * delta + 7.0 * velocity_delta - acceleration_delta
    c5 = 6.0 * delta - 3.0 * velocity_delta + 0.5 * acceleration_delta
    u2, u3, u4, u5 = u * u, u**3, u**4, u**5
    q = c0 + c1*u + c2*u2 + c3*u3 + c4*u4 + c5*u5
    dq = (c1 + 2*c2*u + 3*c3*u2 + 4*c4*u3 + 5*c5*u4) / h
    ddq = (2*c2 + 6*c3*u + 12*c4*u2 + 20*c5*u3) / h**2
    return q, dq, ddq, index


def plan_path(
    graph,
    joint_types: tuple[str, ...],
    start_positions: np.ndarray,
    goal_pose: np.ndarray,
    duration: float,
    point_count: int,
    control_period: float,
    options: dict[str, float | int],
) -> PlannedPath:
    names = graph.joint_names
    seed = dict(zip(names, start_positions))
    start_pose = forward_kinematics(graph, seed)
    point_times = np.linspace(0.0, duration, point_count)
    waypoint_positions = []
    minimum_singular_values = []
    for index, timestamp in enumerate(point_times):
        u = float(timestamp / duration)
        target = interpolate_pose(start_pose, goal_pose, u)
        result = solve_dls(
            graph, target, seed,
            max_iterations=int(options["max_iterations"]),
            position_tolerance=float(options["position_tolerance"]),
            orientation_tolerance=float(options["orientation_tolerance"]),
            damping=float(options["damping"]),
            orientation_scale=float(options["orientation_scale"]),
            max_step=float(options["max_step"]),
        )
        if result.status != "reached":
            raise ValueError(
                f"MCI no convergió en el punto {index + 1}/{point_count}: "
                f"residuo {result.position_error:.3g} m y {result.orientation_error:.3g} rad. "
                "Prueba otra meta o aumenta N."
            )
        q = np.asarray(result.positions, dtype=float)
        if index:
            for joint_index, kind in enumerate(joint_types):
                if kind == "continuous":
                    q[joint_index] += 2.0 * math.pi * round(
                        (waypoint_positions[-1][joint_index] - q[joint_index]) / (2.0 * math.pi))
            delta = np.abs(q - waypoint_positions[-1])
            for joint_index, kind in enumerate(joint_types):
                limit = float(options["max_prismatic_increment"] if kind == "prismatic"
                              else options["max_angular_increment"])
                if delta[joint_index] > limit:
                    raise ValueError(
                        f"Salto articular excesivo en {names[joint_index]} entre los puntos "
                        f"{index} y {index + 1}; aumenta N."
                    )
        if point_count > 1:
            jacobian = geometric_jacobian(graph, dict(zip(names, q))).matrix
            scaling = np.diag([1.0, 1.0, 1.0, *([float(options["orientation_scale"])] * 3)])
            singular_values = np.linalg.svd(scaling @ jacobian, compute_uv=False)
            sigma_min = float(np.min(singular_values))
            if sigma_min < float(options["singularity_threshold"]):
                raise ValueError(
                    f"El punto {index + 1}/{point_count} queda demasiado cerca de una singularidad "
                    f"(σmin={sigma_min:.3g}); cambia la meta o el recorrido."
                )
        else:
            sigma_min = math.nan
        waypoint_positions.append(q)
        minimum_singular_values.append(sigma_min)
        seed = dict(zip(names, q))

    q_points = unwrap_joint_path(np.asarray(waypoint_positions, dtype=float), joint_types)
    q_velocity = np.zeros_like(q_points)
    q_acceleration = np.zeros_like(q_points)
    if len(q_points) > 2:
        q_velocity[1:-1] = (q_points[2:] - q_points[:-2]) / (
            point_times[2:, None] - point_times[:-2, None])
        half_intervals = 0.5 * (point_times[2:, None] - point_times[:-2, None])
        q_acceleration[1:-1] = (
            q_points[2:] - 2.0 * q_points[1:-1] + q_points[:-2]) / (half_intervals**2)
    q_velocity[0] = 0.0
    q_velocity[-1] = 0.0

    control_count = max(2, int(math.ceil(duration / control_period)) + 1)
    control_times = np.linspace(0.0, duration, control_count)
    q_refs, dq_refs, ddq_refs = [], [], []
    max_position_deviation = 0.0
    max_orientation_deviation = 0.0
    joint_specs = [vertex.joint for vertex in graph.vertices]
    for timestamp in control_times:
        q_ref, dq_ref, ddq_ref, _ = hermite_sample(
            float(timestamp), point_times, q_points, q_velocity, q_acceleration)
        for joint_index, spec in enumerate(joint_specs):
            if spec.lower is not None and q_ref[joint_index] < spec.lower - 1e-8:
                raise ValueError(f"La interpolación excede el límite inferior de {spec.name}; aumenta N.")
            if spec.upper is not None and q_ref[joint_index] > spec.upper + 1e-8:
                raise ValueError(f"La interpolación excede el límite superior de {spec.name}; aumenta N.")
        desired_pose = interpolate_pose(start_pose, goal_pose, float(timestamp / duration))
        actual_pose = forward_kinematics(graph, dict(zip(names, q_ref)))
        _, position_deviation, orientation_deviation = pose_error(desired_pose, actual_pose)
        max_position_deviation = max(max_position_deviation, position_deviation)
        max_orientation_deviation = max(max_orientation_deviation, orientation_deviation)
        q_refs.append(q_ref)
        dq_refs.append(dq_ref)
        ddq_refs.append(ddq_ref)

    if max_position_deviation > float(options["maximum_path_position_error"]):
        raise ValueError(
            f"La interpolación articular se separa hasta {max_position_deviation:.3g} m "
            "del recorrido cartesiano; aumenta N."
        )
    if max_orientation_deviation > float(options["maximum_path_orientation_error"]):
        raise ValueError(
            f"La interpolación articular se separa hasta {max_orientation_deviation:.3g} rad "
            "del recorrido cartesiano; aumenta N."
        )

    return PlannedPath(
        duration, point_times, q_points, q_velocity, q_acceleration, control_times,
        np.asarray(q_refs), np.asarray(dq_refs), np.asarray(ddq_refs),
        np.asarray(minimum_singular_values), max_position_deviation,
        max_orientation_deviation,
    )


class CartesianPlanner(Node):
    def __init__(self) -> None:
        super().__init__("final_cartesian_trajectory_planner")
        for name, default in (
            ("robot", "ur5e"), ("robot_description", ""), ("base_link", ""),
            ("tip_link", ""), ("joint_names", [""]), ("joint_types", [""]),
            ("joint_state_topic", "/joint_states"),
            ("target_topic", "/manipulator/final_cartesian_control/target"),
            ("current_pose_topic", "/manipulator/final_cartesian_control/current_pose"),
            ("reference_topic", "/manipulator/final_cartesian_control/reference"),
            ("stop_topic", "/manipulator/final_cartesian_control/stop"),
            ("status_topic", "/manipulator/final_cartesian_control/status"),
            ("log_file", "/tmp/manipulator_robot/final_cartesian_trajectory.csv"),
            ("control_period", 0.005), ("max_iterations", 300),
            ("position_tolerance", 1e-4), ("orientation_tolerance", 1e-3),
            ("damping", 0.05), ("orientation_scale", 0.25), ("max_step", 0.2),
            ("singularity_threshold", 1e-4), ("max_angular_increment", 0.25),
            ("max_prismatic_increment", 0.02),
            ("maximum_path_position_error", 0.002),
            ("maximum_path_orientation_error", 0.02), ("minimum_points", 2),
            ("maximum_points", 1001), ("default_points", 101), ("maximum_duration", 30.0),
            ("settled_velocity_tolerance", 0.02),
        ):
            self.declare_parameter(name, default)

        description = str(self.get_parameter("robot_description").value)
        base_link = str(self.get_parameter("base_link").value)
        tip_link = str(self.get_parameter("tip_link").value)
        if not description or not base_link or not tip_link:
            raise RuntimeError("robot_description, base_link y tip_link son obligatorios")
        self.graph = build_kinematic_graph(description, base_link, tip_link)
        self.joint_names = tuple(str(value) for value in self.get_parameter("joint_names").value)
        self.joint_types = tuple(str(value) for value in self.get_parameter("joint_types").value)
        if self.graph.joint_names != self.joint_names or len(self.joint_types) != len(self.joint_names):
            raise RuntimeError("Los joints del modelo cinemático no coinciden con la configuración")
        options = [
            "max_iterations", "position_tolerance", "orientation_tolerance", "damping",
            "orientation_scale", "max_step", "singularity_threshold", "max_angular_increment",
            "max_prismatic_increment", "maximum_path_position_error",
            "maximum_path_orientation_error", "minimum_points", "maximum_points",
            "maximum_duration", "settled_velocity_tolerance",
        ]
        self.options = {name: self.get_parameter(name).value for name in options}
        self.positions: dict[str, float] = {}
        self.velocities: dict[str, float] = {}
        self.state_wall = None
        self.state_lock = threading.Lock()
        self.state_ready = False
        self.plan_executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="cartesian_mci")
        self.plan_future: Future | None = None
        self.plan_generation = 0
        self.plan_result: PlannedPath | None = None
        self.running = False
        self.start_time = None
        self.last_log_time = 0.0
        self.current_point_index = 0
        self.minimum_sigma = math.inf

        self.reference_pub = self.create_publisher(
            JointTrajectory, str(self.get_parameter("reference_topic").value), 1)
        self.current_pose_pub = self.create_publisher(
            Float64MultiArray, str(self.get_parameter("current_pose_topic").value), 1)
        self.status_pub = self.create_publisher(
            String, str(self.get_parameter("status_topic").value), 10)
        self.create_subscription(
            JointState, str(self.get_parameter("joint_state_topic").value), self._on_state, 1)
        self.create_subscription(
            Float64MultiArray, str(self.get_parameter("target_topic").value), self._on_target, 10)
        self.create_subscription(
            Empty, str(self.get_parameter("stop_topic").value), self._on_stop, 10)
        self.timer = self.create_timer(
            float(self.get_parameter("control_period").value), self._tick,
            clock=Clock(clock_type=ClockType.STEADY_TIME))
        log_path = Path(str(self.get_parameter("log_file").value)).expanduser().resolve()
        log_path.parent.mkdir(parents=True, exist_ok=True)
        self.log_stream = log_path.open("w", newline="", encoding="utf-8")
        self.log_writer = csv.writer(self.log_stream)
        self.log_writer.writerow([
            "time_s", "waypoint_index", "N", "x_ref_m", "y_ref_m", "z_ref_m",
            "roll_ref_rad", "pitch_ref_rad", "yaw_ref_rad",
            "x_measured_m", "y_measured_m", "z_measured_m", "x_fk_ref_m",
            "y_fk_ref_m", "z_fk_ref_m", "position_error_m",
            "roll_measured_rad", "pitch_measured_rad", "yaw_measured_rad",
            "roll_fk_ref_rad", "pitch_fk_ref_rad", "yaw_fk_ref_rad",
            "orientation_error_rad", "orientation_error_x_rad", "orientation_error_y_rad",
            "orientation_error_z_rad", "sigma_min_weighted", "path_deviation_m",
            "path_deviation_rad",
        ])
        self.log_stream.flush()
        self.get_logger().info(
            f"Planificador cartesiano listo para {self.get_parameter('robot').value}; "
            f"eslabón final={tip_link}; registro={log_path}")

    def _publish_status(self, text: str) -> None:
        message = String()
        message.data = text
        self.status_pub.publish(message)

    def _on_state(self, message: JointState) -> None:
        if len(message.name) != len(message.position) or len(message.name) != len(message.velocity):
            return
        if not all(math.isfinite(value) for value in (*message.position, *message.velocity)):
            return
        values_q = dict(zip(message.name, message.position))
        values_dq = dict(zip(message.name, message.velocity))
        if not all(name in values_q and name in values_dq for name in self.joint_names):
            return
        with self.state_lock:
            self.positions = {name: float(values_q[name]) for name in self.joint_names}
            self.velocities = {name: float(values_dq[name]) for name in self.joint_names}
            self.state_wall = time.monotonic()
            self.state_ready = True

    def _on_target(self, message: Float64MultiArray) -> None:
        if self.running or (self.plan_future is not None and not self.plan_future.done()):
            self._publish_status("Objetivo rechazado: ya hay un cálculo o trayectoria en curso.")
            return
        if len(message.data) != 8 or not all(math.isfinite(value) for value in message.data):
            self._publish_status(
                "Objetivo rechazado: se esperan [duración, N, x, y, z, roll, pitch, yaw] finitos.")
            return
        duration = float(message.data[0])
        point_value = float(message.data[1])
        point_count = int(round(point_value))
        if (duration <= 0.0 or duration > float(self.options["maximum_duration"]) or
                abs(point_value - point_count) > 1e-9 or
                point_count < int(self.options["minimum_points"]) or
                point_count > int(self.options["maximum_points"])):
            self._publish_status(
                f"Objetivo rechazado: duración ≤ {self.options['maximum_duration']} s y "
                f"N entero entre {self.options['minimum_points']} y {self.options['maximum_points']}.")
            return
        with self.state_lock:
            if not self.state_ready or self.state_wall is None or time.monotonic() - self.state_wall > 0.15:
                self._publish_status("Objetivo rechazado: /joint_states no está actualizado.")
                return
            q_start = np.array([self.positions[name] for name in self.joint_names], dtype=float)
            dq_start = np.array([self.velocities[name] for name in self.joint_names], dtype=float)
        velocity_tolerance = float(self.options["settled_velocity_tolerance"])
        if np.max(np.abs(dq_start)) > velocity_tolerance:
            self._publish_status(
                f"Objetivo rechazado: el brazo aún se mueve; espera a que |dq| ≤ "
                f"{velocity_tolerance:g} antes de planificar.")
            return
        goal_pose = pose_from_xyz_rpy(message.data[2:8])
        self.plan_generation += 1
        generation = self.plan_generation
        self.plan_future = self.plan_executor.submit(
            plan_path, self.graph, self.joint_types, q_start, goal_pose, duration,
            point_count, float(self.get_parameter("control_period").value), dict(self.options))
        self._publish_status(f"Calculando MCI en {point_count} puntos; el brazo permanece quieto.")
        self.get_logger().info(f"Calculando trayectoria cartesiana con N={point_count}.")
        self.pending_generation = generation
        self.pending_duration = duration
        self.pending_goal = goal_pose

    def _on_stop(self, _message: Empty) -> None:
        self.plan_generation += 1
        if self.plan_future is not None and not self.plan_future.done():
            self.plan_future.cancel()
        self.plan_future = None
        self.running = False
        self.plan_result = None
        self._publish_status("Parada solicitada; el controlador mantendrá la postura medida.")

    def _start_if_planned(self) -> None:
        if self.plan_future is None or not self.plan_future.done():
            return
        future = self.plan_future
        self.plan_future = None
        try:
            result = future.result()
        except Exception as error:
            self._publish_status(f"Trayectoria rechazada: {error}")
            self.get_logger().warning(f"Plan cartesiano rechazado: {error}")
            return
        if getattr(self, "pending_generation", -1) != self.plan_generation:
            return
        self.plan_result = result
        self.start_time = self.get_clock().now()
        self.running = True
        self.current_point_index = 0
        self.minimum_sigma = float(np.nanmin(result.minimum_singular_values))
        self._publish_status(
            f"Trayectoria en ejecución: N={len(result.waypoint_times)}; "
            f"desviación validada ≤ {result.maximum_position_deviation:.3g} m, "
            f"{result.maximum_orientation_deviation:.3g} rad.")

    def _publish_reference(self, elapsed: float) -> tuple[np.ndarray, np.ndarray, np.ndarray, int]:
        assert self.plan_result is not None
        result = self.plan_result
        q_ref, dq_ref, ddq_ref, segment = hermite_sample(
            elapsed, result.waypoint_times, result.waypoint_positions,
            result.waypoint_velocities, result.waypoint_accelerations)
        point = JointTrajectoryPoint()
        nanoseconds = int(round(min(elapsed, result.duration) * 1e9))
        point.time_from_start.sec = nanoseconds // 1_000_000_000
        point.time_from_start.nanosec = nanoseconds % 1_000_000_000
        point.positions = [float(value) for value in q_ref]
        point.velocities = [float(value) for value in dq_ref]
        point.accelerations = [float(value) for value in ddq_ref]
        reference = JointTrajectory()
        reference.header.stamp = self.get_clock().now().to_msg()
        reference.joint_names = list(self.joint_names)
        reference.points = [point]
        self.reference_pub.publish(reference)
        self.current_point_index = segment + 1
        return q_ref, dq_ref, ddq_ref, segment

    def _tick(self) -> None:
        self._start_if_planned()
        with self.state_lock:
            state_ready = self.state_ready
            q_measured = np.array([self.positions.get(name, 0.0) for name in self.joint_names])
        if state_ready:
            pose = forward_kinematics(self.graph, dict(zip(self.joint_names, q_measured)))
            current_message = Float64MultiArray()
            current_message.data = [float(value) for value in xyz_rpy_from_pose(pose)]
            self.current_pose_pub.publish(current_message)
        if not self.running or self.plan_result is None:
            return
        now = self.get_clock().now()
        elapsed = max(0.0, (now - self.start_time).nanoseconds * 1e-9)
        elapsed = min(elapsed, self.plan_result.duration)
        self._publish_reference(elapsed)
        self._write_log(elapsed, q_measured)
        if elapsed >= self.plan_result.duration:
            self.running = False
            self._publish_status("Trayectoria completada; el controlador mantiene el destino.")

    def _write_log(self, elapsed: float, q_measured: np.ndarray) -> None:
        if time.monotonic() - self.last_log_time < 0.02:
            return
        self.last_log_time = time.monotonic()
        assert self.plan_result is not None
        result = self.plan_result
        q_ref, _, _, segment = hermite_sample(
            elapsed, result.waypoint_times, result.waypoint_positions,
            result.waypoint_velocities, result.waypoint_accelerations)
        desired_pose = interpolate_pose(
            forward_kinematics(self.graph, dict(zip(self.joint_names, result.waypoint_positions[0]))),
            getattr(self, "pending_goal"), elapsed / result.duration)
        actual_pose = forward_kinematics(self.graph, dict(zip(self.joint_names, q_measured)))
        error, position_error, orientation_error = pose_error(desired_pose, actual_pose)
        fk_reference = forward_kinematics(self.graph, dict(zip(self.joint_names, q_ref)))
        _, deviation_position, deviation_orientation = pose_error(desired_pose, fk_reference)
        desired_rpy = xyz_rpy_from_pose(desired_pose)[3:]
        measured_rpy = xyz_rpy_from_pose(actual_pose)[3:]
        reference_rpy = xyz_rpy_from_pose(fk_reference)[3:]
        sigma_index = min(segment, len(result.minimum_singular_values) - 1)
        row = [elapsed, segment + 1, len(result.waypoint_times),
               *desired_pose[:3, 3], *desired_rpy,
               *actual_pose[:3, 3], *fk_reference[:3, 3], position_error,
               *measured_rpy, *reference_rpy, orientation_error, *error[3:],
               result.minimum_singular_values[sigma_index],
               deviation_position, deviation_orientation]
        self.log_writer.writerow([f"{float(value):.12g}" for value in row])
        self.log_stream.flush()

    def destroy_node(self) -> None:
        self.plan_generation += 1
        if self.plan_future is not None:
            self.plan_future.cancel()
        self.plan_executor.shutdown(wait=False, cancel_futures=True)
        if hasattr(self, "log_stream") and not self.log_stream.closed:
            self.log_stream.flush()
            self.log_stream.close()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CartesianPlanner()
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


if __name__ == "__main__":
    main()
