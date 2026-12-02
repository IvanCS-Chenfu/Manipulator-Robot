"""Regulación normal de fuerza y trayectoria tangencial sobre una mesa."""

from __future__ import annotations

import csv
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped, WrenchStamped
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray, String

from manipulator_core.dynamics import RigidBodyDynamics
from manipulator_core.jacobian import geometric_jacobian
from manipulator_core.urdf_graph import forward_kinematics


def _skew(vector: np.ndarray) -> np.ndarray:
    x, y, z = vector
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


class ForceController(Node):
    def __init__(self) -> None:
        super().__init__('force_controller')
        defaults = (
            ('robot', 'ur5e'), ('robot_description', ''), ('base_link', ''),
            ('tip_link', ''), ('sensor_frame_link', ''), ('joint_names', ['']),
            ('gazebo_effort_signs', [1.0]), ('effort_limits', [1.0]),
            ('base_link_pose', [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            ('table_height', 0.76), ('tip_offset', [0.0, 0.0, 0.0]),
            ('table_bounds', [-0.55, 0.55, -0.35, 0.35]),
            ('sensor_force_sign', 1.0), ('gravity_base', [0.0, 0.0, -9.81]),
            ('approach_clearance', 0.04), ('seek_speed', 0.01),
            ('approach_timeout', 20.0), ('seek_timeout', 10.0),
            ('contact_threshold', 0.25), ('contact_loss_threshold', -0.35),
            ('contact_height_tolerance', 0.03),
            ('max_force', 12.0), ('control_period', 0.005),
            ('max_line_speed', 0.02),
            ('state_timeout', 0.3), ('sensor_timeout', 0.4),
            ('log_flush_period', 0.5),
            ('position_kp', [500.0, 500.0, 350.0]),
            ('position_kd', [45.0, 45.0, 35.0]),
            ('tangent_kp', [180.0, 180.0]),
            ('tangent_kd', [24.0, 24.0]),
            ('force_kp', 0.35), ('force_ki', 1.5),
            ('force_integral_limit', 3.0), ('position_tolerance', 0.004),
            ('orientation_kp', [8.0, 8.0, 8.0]),
            ('orientation_kd', [0.5, 0.5, 0.5]),
            ('force_ramp_duration', 0.75),
            ('manual_linear_speed', 0.025), ('manual_angular_speed', 0.20),
            ('sensor_topic', '/manipulator/force/ur5e/wrench'),
            ('joint_state_topic', '/manipulator/force/ur5e/joint_states'),
            ('effort_topic', '/manipulator/force/ur5e/effort'),
            ('target_topic', '/manipulator/force/ur5e/target'),
            ('jog_topic', '/manipulator/force/ur5e/jog'),
            ('force_command_topic', '/manipulator/force/ur5e/force'),
            ('strategy_topic', '/manipulator/force/ur5e/strategy'),
            ('line_topic', '/manipulator/force/ur5e/line'),
            ('action_topic', '/manipulator/force/ur5e/action'),
            ('pose_topic', '/manipulator/force/ur5e/pose'),
            ('status_topic', '/manipulator/force/ur5e/status'),
            ('log_file', '/tmp/manipulator_robot/force_ur5e.csv'),
        )
        for name, value in defaults:
            self.declare_parameter(name, value)

        description = str(self.get_parameter('robot_description').value)
        self.base_link = str(self.get_parameter('base_link').value)
        self.tip_link = str(self.get_parameter('tip_link').value)
        self.sensor_frame_link = str(self.get_parameter('sensor_frame_link').value)
        if not all((description, self.base_link, self.tip_link, self.sensor_frame_link)):
            raise RuntimeError('Faltan robot_description o enlaces de la cadena')
        self.model = RigidBodyDynamics(description, self.base_link, self.tip_link)
        self.joint_names = tuple(str(v) for v in self.get_parameter('joint_names').value)
        if self.model.joint_names != self.joint_names:
            raise ValueError('joint_names no coincide con el orden cinemático del URDF')
        self.dof = len(self.joint_names)
        self.signs = self._vector('gazebo_effort_signs', self.dof)
        self.effort_limits = self._vector('effort_limits', self.dof)
        if np.any(~np.isin(self.signs, (-1.0, 1.0))) or np.any(self.effort_limits <= 0.0):
            raise ValueError('Los signos deben ser ±1 y los límites positivos')
        self.base_link_pose = self._vector('base_link_pose', 6)
        self.tip_offset = self._vector('tip_offset', 3)
        self.gravity = self._vector('gravity_base', 3)
        self.sensor_force_sign = float(self.get_parameter('sensor_force_sign').value)
        if self.sensor_force_sign not in (-1.0, 1.0):
            raise ValueError('sensor_force_sign debe ser +1 o -1')
        self.table_height = float(self.get_parameter('table_height').value)
        self.table_bounds = self._vector('table_bounds', 4)
        self.clearance = float(self.get_parameter('approach_clearance').value)
        self.seek_speed = float(self.get_parameter('seek_speed').value)
        self.approach_timeout = float(self.get_parameter('approach_timeout').value)
        self.seek_timeout = float(self.get_parameter('seek_timeout').value)
        self.contact_threshold = float(self.get_parameter('contact_threshold').value)
        self.contact_loss_threshold = float(self.get_parameter('contact_loss_threshold').value)
        self.contact_height_tolerance = float(self.get_parameter('contact_height_tolerance').value)
        self.max_force = float(self.get_parameter('max_force').value)
        self.max_line_speed = float(self.get_parameter('max_line_speed').value)
        self.state_timeout = float(self.get_parameter('state_timeout').value)
        self.sensor_timeout = float(self.get_parameter('sensor_timeout').value)
        self.log_flush_period = float(self.get_parameter('log_flush_period').value)
        self.position_tolerance = float(self.get_parameter('position_tolerance').value)
        self.orientation_kp = self._vector('orientation_kp', 3)
        self.orientation_kd = self._vector('orientation_kd', 3)
        self.force_ramp_duration = float(self.get_parameter('force_ramp_duration').value)
        self.manual_linear_speed = float(self.get_parameter('manual_linear_speed').value)
        self.manual_angular_speed = float(self.get_parameter('manual_angular_speed').value)
        self.position_kp = self._vector('position_kp', 3)
        self.position_kd = self._vector('position_kd', 3)
        self.tangent_kp = self._vector('tangent_kp', 2)
        self.tangent_kd = self._vector('tangent_kd', 2)
        self.force_kp = float(self.get_parameter('force_kp').value)
        self.force_ki = float(self.get_parameter('force_ki').value)
        self.integral_limit = float(self.get_parameter('force_integral_limit').value)
        self.control_period = float(self.get_parameter('control_period').value)
        if min(self.clearance, self.seek_speed, self.max_force, self.state_timeout,
               self.sensor_timeout, self.control_period, self.integral_limit,
               self.approach_timeout, self.seek_timeout, self.max_line_speed,
               self.log_flush_period, self.force_ramp_duration,
               self.manual_linear_speed, self.manual_angular_speed,
               self.contact_height_tolerance) <= 0.0:
            raise ValueError('Distancias, límites y periodos deben ser positivos')

        self.positions: dict[str, float] = {}
        self.velocities: dict[str, float] = {}
        self.state_wall: float | None = None
        self.sensor_wall: float | None = None
        self.sensor_wrench = np.zeros(6)
        self.sensor_bias_base = np.zeros(3)
        self.target_world: np.ndarray | None = None
        self.manual_target_world: np.ndarray | None = None
        self.manual_target_rotation_world: np.ndarray | None = None
        self.manual_reference_world: np.ndarray | None = None
        self.manual_reference_rotation_world: np.ndarray | None = None
        self.hold_world: np.ndarray | None = None
        self.line_end_world: np.ndarray | None = None
        self.line_duration = 0.0
        self.force_desired = 0.0
        self.strategy = 'abierto'
        self.phase = 'ESPERA'
        self.force_integral = 0.0
        self.last_step_wall = time.monotonic()
        self.last_log_flush_wall = self.last_step_wall
        self.operation_start_wall = self.last_step_wall
        self.phase_start_wall = self.last_step_wall
        self.force_ramp_start_wall = self.last_step_wall
        self.force_ramp_initial = 0.0
        self.contact_loss_count = 0
        self.saturated = False
        self.last_measured_force = 0.0
        self.log_path = Path(str(self.get_parameter('log_file').value)).expanduser().resolve()
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        self.log_stream = self.log_path.open('w', newline='', encoding='utf-8')
        self.writer = csv.writer(self.log_stream)
        self.writer.writerow([
            'time_s', 'robot', 'phase', 'strategy', 'force_desired_n',
            'force_measured_n', 'force_error_n', 'sensor_valid', 'contact',
            'x_ref_m', 'y_ref_m', 'z_ref_m', 'x_m', 'y_m', 'z_m',
            'x_error_m', 'y_error_m', 'z_error_m',
            *[f'tau_{name}_nm' for name in self.joint_names], 'saturated',
        ])

        topic = lambda name: str(self.get_parameter(name).value)
        self.effort_pub = self.create_publisher(Float64MultiArray, topic('effort_topic'), 10)
        self.pose_pub = self.create_publisher(PoseStamped, topic('pose_topic'), 10)
        self.status_pub = self.create_publisher(String, topic('status_topic'), 10)
        self.create_subscription(JointState, topic('joint_state_topic'), self._on_joint_state, 10)
        self.create_subscription(WrenchStamped, topic('sensor_topic'), self._on_sensor, 10)
        self.create_subscription(PointStamped, topic('target_topic'), self._on_target, 10)
        self.create_subscription(Float64MultiArray, topic('jog_topic'), self._on_jog, 10)
        self.create_subscription(Float64, topic('force_command_topic'), self._on_force_command, 10)
        self.create_subscription(String, topic('strategy_topic'), self._on_strategy, 10)
        self.create_subscription(Float64MultiArray, topic('line_topic'), self._on_line, 10)
        self.create_subscription(String, topic('action_topic'), self._on_action, 10)
        self.timer = self.create_timer(
            self.control_period, self._step, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self._status('ESPERA: elija estrategia y configure fuerza y punto sobre la mesa')

    def _vector(self, name: str, expected: int) -> np.ndarray:
        result = np.asarray(self.get_parameter(name).value, dtype=float)
        if result.shape != (expected,) or not np.all(np.isfinite(result)):
            raise ValueError(f'{name} debe contener {expected} valores finitos')
        return result

    def _ordered(self, values: dict[str, float]) -> np.ndarray:
        return np.asarray([values[name] for name in self.joint_names], dtype=float)

    def _on_joint_state(self, message: JointState) -> None:
        if len(message.name) != len(message.position) or len(message.name) != len(message.velocity):
            return
        if not np.all(np.isfinite((*message.position, *message.velocity))):
            return
        self.positions.update(dict(zip(message.name, message.position)))
        self.velocities.update(dict(zip(message.name, message.velocity)))
        if all(n in self.positions and n in self.velocities for n in self.joint_names):
            self.state_wall = time.monotonic()

    def _on_sensor(self, message: WrenchStamped) -> None:
        if message.header.frame_id != self.sensor_frame_link:
            return
        wrench = np.array([
            message.wrench.force.x, message.wrench.force.y, message.wrench.force.z,
            message.wrench.torque.x, message.wrench.torque.y, message.wrench.torque.z,
        ], dtype=float)
        if np.all(np.isfinite(wrench)):
            self.sensor_wrench = wrench
            self.sensor_wall = time.monotonic()

    def _world_rotation(self) -> np.ndarray:
        roll, pitch, yaw = self.base_link_pose[3:]
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)
        return np.array([
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ])

    def _world_position(self, point_base: np.ndarray) -> np.ndarray:
        return self.base_link_pose[:3] + self._world_rotation() @ point_base

    def _base_position(self, point_world: np.ndarray) -> np.ndarray:
        return self._world_rotation().T @ (point_world - self.base_link_pose[:3])

    @staticmethod
    def _rotation_error(current: np.ndarray, target: np.ndarray) -> np.ndarray:
        """Vector de error de orientación, expresado en el marco world."""
        relative = current @ target.T
        cosine = float(np.clip((np.trace(relative) - 1.0) * 0.5, -1.0, 1.0))
        angle = math.acos(cosine)
        skew_vector = np.array([
            relative[2, 1] - relative[1, 2],
            relative[0, 2] - relative[2, 0],
            relative[1, 0] - relative[0, 1],
        ])
        if angle < 1e-7:
            return 0.5 * skew_vector
        if math.pi - angle < 1e-5:
            values, vectors = np.linalg.eigh((relative + np.eye(3)) * 0.5)
            axis = vectors[:, int(np.argmax(values))]
            norm = float(np.linalg.norm(axis))
            if norm < 1e-9:
                return np.zeros(3)
            axis /= norm
            if np.dot(axis, skew_vector) < 0.0:
                axis = -axis
            return angle * axis
        return angle / (2.0 * math.sin(angle)) * skew_vector

    @staticmethod
    def _rotation_from_vector(vector: np.ndarray) -> np.ndarray:
        angle = float(np.linalg.norm(vector))
        if angle < 1e-9:
            return np.eye(3) + _skew(vector)
        axis = vector / angle
        cross = _skew(axis)
        return np.eye(3) + math.sin(angle) * cross + (1.0 - math.cos(angle)) * (cross @ cross)

    def _pose_and_jacobian(self):
        q = self._ordered(self.positions)
        qd = self._ordered(self.velocities)
        mapping = dict(zip(self.joint_names, q))
        pose = forward_kinematics(self.model.graph, mapping)
        jacobian = geometric_jacobian(self.model.graph, mapping).matrix
        offset_base = pose[:3, :3] @ self.tip_offset
        point_base = pose[:3, 3] + offset_base
        linear_jacobian = jacobian[:3] - _skew(offset_base) @ jacobian[3:]
        angular_jacobian = jacobian[3:]
        linear_velocity = linear_jacobian @ qd
        angular_velocity = angular_jacobian @ qd
        return (q, qd, pose, point_base, linear_jacobian, linear_velocity,
                angular_jacobian, angular_velocity)

    def _measured_force(self) -> tuple[float, bool, np.ndarray]:
        valid = self.sensor_wall is not None and time.monotonic() - self.sensor_wall <= self.sensor_timeout
        if not valid or self.state_wall is None:
            return 0.0, False, np.zeros(3)
        q = self._ordered(self.positions)
        sensor_pose = forward_kinematics(
            self.model.graph, dict(zip(self.joint_names, q)))
        raw_base = sensor_pose[:3, :3] @ self.sensor_wrench[:3]
        normal_base = self._world_rotation().T @ np.array([0.0, 0.0, 1.0])
        measured = self.sensor_force_sign * float(np.dot(raw_base - self.sensor_bias_base, normal_base))
        return measured, True, raw_base

    def _on_target(self, message: PointStamped) -> None:
        if message.header.frame_id not in {'world', 'table'}:
            self._status('ERROR: el punto XYZ debe expresarse en world/table')
            return
        point = np.array([message.point.x, message.point.y, message.point.z], dtype=float)
        if not np.all(np.isfinite(point)) or abs(point[2] - self.table_height) > 0.01:
            self._status(f'ERROR: Z debe coincidir con la mesa ({self.table_height:.3f} m)')
            return
        if not (self.table_bounds[0] <= point[0] <= self.table_bounds[1] and
                self.table_bounds[2] <= point[1] <= self.table_bounds[3]):
            self._status('ERROR: el punto queda fuera de la zona segura de la mesa')
            return
        self.target_world = point

    def _on_jog(self, message: Float64MultiArray) -> None:
        delta = np.asarray(message.data, dtype=float)
        if delta.shape != (6,) or not np.all(np.isfinite(delta)):
            self._status('ERROR: el jog requiere dx,dy,dz,droll,dpitch,dyaw finitos')
            return
        if self.phase != 'MANUAL' or self.manual_target_world is None:
            self._status('El jog solo está habilitado durante el movimiento manual')
            return
        if np.linalg.norm(delta[:3]) > 0.051 or np.linalg.norm(delta[3:]) > 0.351:
            self._status('ERROR: el incremento de jog supera el límite seguro por comando')
            return
        if self.dof < 6 and np.linalg.norm(delta[3:]) > 1e-12:
            self._status('Este robot no dispone de los seis DoF necesarios para el jog de orientación completo')
            return
        candidate = self.manual_target_world + delta[:3]
        def distance_to_table_region(xy):
            closest = np.array([
                np.clip(xy[0], self.table_bounds[0], self.table_bounds[1]),
                np.clip(xy[1], self.table_bounds[2], self.table_bounds[3]),
            ])
            return float(np.linalg.norm(xy - closest))
        if distance_to_table_region(candidate[:2]) > distance_to_table_region(self.manual_target_world[:2]) + 1e-9:
            self._status('Jog rechazado: no alejes la herramienta de la zona de la mesa')
            return
        if candidate[2] < self.table_height - 0.03 or candidate[2] > self.table_height + 1.0:
            self._status('Jog rechazado: Z debe permanecer en el rango seguro alrededor de la mesa')
            return
        self.manual_target_world = candidate
        self.manual_target_rotation_world = (
            self._rotation_from_vector(delta[3:]) @ self.manual_target_rotation_world)
        self._status(
            f'MANUAL: objetivo XYZ=({candidate[0]:+.3f}, {candidate[1]:+.3f}, '
            f'{candidate[2]:+.3f}) m; orientación actualizada')

    def _on_force_command(self, message: Float64) -> None:
        if math.isfinite(message.data) and 0.0 < message.data <= self.max_force:
            self.force_desired = float(message.data)
        else:
            self._status(f'ERROR: la fuerza debe estar entre 0 y {self.max_force:.1f} N')

    def _on_strategy(self, message: String) -> None:
        value = message.data.strip().lower()
        if value in {'abierto', 'cerrado'} and self.phase in {'ESPERA', 'MANUAL', 'COMPLETADO', 'ERROR'}:
            self.strategy = value
            self._status(f'Estrategia seleccionada: bucle {value}')

    def _on_line(self, message: Float64MultiArray) -> None:
        values = np.asarray(message.data, dtype=float)
        if values.shape != (4,) or not np.all(np.isfinite(values)) or values[3] <= 0.0:
            self._status('ERROR: la línea requiere X2,Y2,Z2 y duración positiva')
            return
        end = values[:3]
        if abs(end[2] - self.table_height) > 0.01:
            self._status(f'ERROR: Z final debe coincidir con la mesa ({self.table_height:.3f} m)')
            return
        if not (self.table_bounds[0] <= end[0] <= self.table_bounds[1] and
                self.table_bounds[2] <= end[1] <= self.table_bounds[3]):
            self._status('ERROR: el extremo queda fuera de la zona segura de la mesa')
            return
        # La trayectoria especifica XY; conserva la altura medida al contacto
        # para que la referencia nominal no introduzca un cambio de Z.
        end[2] = self.hold_world[2] if self.hold_world is not None else self.table_height
        start = self.hold_world if self.hold_world is not None else self.target_world
        distance = float(np.linalg.norm(end[:2] - start[:2])) if start is not None else 0.0
        if distance / float(values[3]) > self.max_line_speed:
            self._status(f'ERROR: reduzca la velocidad de línea a {self.max_line_speed:.3f} m/s o menos')
            return
        self.line_end_world = end.copy()
        self.line_duration = float(values[3])

    def _on_action(self, message: String) -> None:
        action = message.data.strip().lower()
        if action == 'stop':
            self.phase = 'ESPERA'
            self.force_integral = 0.0
            self._status('Parada solicitada; se mantiene compensación gravitatoria')
            return
        if action == 'manual':
            if self.force_desired <= 0.0:
                self._status('ERROR: configure una fuerza positiva antes del movimiento manual')
                return
            if self.state_wall is None or self.sensor_wall is None:
                self._status('ERROR: no llegan /joint_states o la medida fuerza/par')
                return
            if (time.monotonic() - self.state_wall > self.state_timeout or
                    time.monotonic() - self.sensor_wall > self.sensor_timeout):
                self._status('ERROR: estado articular o medida fuerza/par caducados')
                return
            _q, _qd, pose, point_base, *_ = self._pose_and_jacobian()
            self.manual_target_world = self._world_position(point_base)
            self.manual_target_rotation_world = self._world_rotation() @ pose[:3, :3]
            self.manual_reference_world = self.manual_target_world.copy()
            self.manual_reference_rotation_world = self.manual_target_rotation_world.copy()
            self.sensor_bias_base = self._sensor_raw_base()
            self.force_integral = 0.0
            self.contact_loss_count = 0
            self.phase = 'MANUAL'
            self.operation_start_wall = time.monotonic()
            self.phase_start_wall = self.operation_start_wall
            self._status('MANUAL: use los incrementos XYZ y de orientación hasta tocar la mesa')
            return
        if action == 'align_down':
            if self.phase != 'MANUAL' or self.manual_target_rotation_world is None:
                self._status('Alineación rechazada: inicie primero el movimiento manual')
                return
            if self.dof < 6:
                self._status('La herramienta de este robot ya tiene orientación vertical fija')
                return
            current_axis = self.manual_target_rotation_world[:, 2]
            desired_axis = np.array([0.0, 0.0, -1.0])
            cross = np.cross(current_axis, desired_axis)
            sine = float(np.linalg.norm(cross))
            cosine = float(np.clip(np.dot(current_axis, desired_axis), -1.0, 1.0))
            if sine > 1e-8:
                rotation_delta = (cross / sine) * math.atan2(sine, cosine)
            elif cosine < 0.0:
                rotation_delta = self.manual_target_rotation_world[:, 0] * math.pi
            else:
                rotation_delta = np.zeros(3)
            self.manual_target_rotation_world = (
                self._rotation_from_vector(rotation_delta) @ self.manual_target_rotation_world)
            self._status('MANUAL: orientando el eje Z de la herramienta hacia la mesa')
            return
        if action == 'start':
            if self.target_world is None or self.force_desired <= 0.0:
                self._status('ERROR: configure primero XYZ y la fuerza')
                return
            if self.state_wall is None or self.sensor_wall is None:
                self._status('ERROR: no llegan /joint_states o la medida fuerza/par')
                return
            if time.monotonic() - self.sensor_wall > self.sensor_timeout:
                self._status('ERROR: la medida fuerza/par está caducada')
                return
            _q, _qd, _pose, _point, _j, _v, _jw, _omega = self._pose_and_jacobian()
            samples = [self._sensor_raw_base() for _ in range(1)]
            self.sensor_bias_base = samples[-1]
            self.manual_target_rotation_world = self._world_rotation() @ _pose[:3, :3]
            self.force_integral = 0.0
            self.contact_loss_count = 0
            self.phase = 'APROXIMACION'
            self.operation_start_wall = time.monotonic()
            self.phase_start_wall = self.operation_start_wall
            self._status('APROXIMACION: desplazamiento hacia el punto sobre la mesa')
            return
        if action == 'line':
            if self.phase != 'MANTENER' or self.hold_world is None:
                self._status('ERROR: complete primero la etapa de fuerza en un punto')
                return
            if self.line_end_world is None:
                self._status('ERROR: configure el extremo de la línea')
                return
            self.phase = 'TRAYECTORIA'
            self.phase_start_wall = time.monotonic()
            self._status('TRAYECTORIA: línea sobre la mesa con fuerza normal regulada')

    def _sensor_raw_base(self) -> np.ndarray:
        q = self._ordered(self.positions)
        pose = forward_kinematics(self.model.graph, dict(zip(self.joint_names, q)))
        return pose[:3, :3] @ self.sensor_wrench[:3]

    def _status(self, message: str) -> None:
        output = String(data=message)
        self.status_pub.publish(output)
        self.get_logger().info(message)

    @staticmethod
    def _quaternion_from_rotation(rotation: np.ndarray) -> np.ndarray:
        trace = float(np.trace(rotation))
        if trace > 0.0:
            scale = math.sqrt(trace + 1.0) * 2.0
            quaternion = np.array([
                (rotation[2, 1] - rotation[1, 2]) / scale,
                (rotation[0, 2] - rotation[2, 0]) / scale,
                (rotation[1, 0] - rotation[0, 1]) / scale,
                0.25 * scale,
            ])
        else:
            index = int(np.argmax(np.diag(rotation)))
            nxt, last = (index + 1) % 3, (index + 2) % 3
            scale = math.sqrt(max(1e-15, 1.0 + rotation[index, index] -
                                  rotation[nxt, nxt] - rotation[last, last])) * 2.0
            vector = np.zeros(3)
            vector[index] = 0.25 * scale
            vector[nxt] = (rotation[nxt, index] + rotation[index, nxt]) / scale
            vector[last] = (rotation[last, index] + rotation[index, last]) / scale
            quaternion = np.array([
                vector[0], vector[1], vector[2],
                (rotation[last, nxt] - rotation[nxt, last]) / scale,
            ])
        return quaternion / np.linalg.norm(quaternion)

    def _publish_pose(self, point_world: np.ndarray, rotation_world: np.ndarray) -> None:
        message = PoseStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'world'
        message.pose.position.x, message.pose.position.y, message.pose.position.z = map(float, point_world)
        (message.pose.orientation.x, message.pose.orientation.y,
         message.pose.orientation.z, message.pose.orientation.w) = map(
             float, self._quaternion_from_rotation(rotation_world))
        self.pose_pub.publish(message)

    def _safe_zero(self) -> None:
        # Ante pérdida de sensor/estado se retira la fuerza de tarea, pero se
        # conserva el sostén gravitatorio con la última configuración válida.
        effort = np.zeros(self.dof)
        if all(name in self.positions for name in self.joint_names):
            q = self._ordered(self.positions)
            zeros = dict.fromkeys(self.joint_names, 0.0)
            effort = self.model.inverse_dynamics(
                dict(zip(self.joint_names, q)), zeros, zeros, self.gravity)
        effort = effort * self.signs
        self.effort_pub.publish(Float64MultiArray(data=[float(v) for v in effort]))

    def _step(self) -> None:
        now = time.monotonic()
        dt = min(max(now - self.last_step_wall, 0.0), 0.02)
        self.last_step_wall = now
        if self.state_wall is None or now - self.state_wall > self.state_timeout:
            self._safe_zero()
            return
        if self.sensor_wall is None or now - self.sensor_wall > self.sensor_timeout:
            if self.phase in {'APROXIMACION', 'BUSQUEDA', 'MANTENER', 'TRAYECTORIA'}:
                self.phase = 'ERROR'
                self._status('ERROR: pérdida o caducidad de la medida fuerza/par')
            self._safe_zero()
            return

        (q, qd, pose, point_base, jacobian, velocity_base,
         angular_jacobian, angular_velocity_base) = self._pose_and_jacobian()
        point_world = self._world_position(point_base)
        world_rotation = self._world_rotation()
        velocity_world = world_rotation @ velocity_base
        rotation_world = world_rotation @ pose[:3, :3]
        angular_velocity_world = world_rotation @ angular_velocity_base
        point_jacobian = np.vstack((jacobian, angular_jacobian))
        measured, sensor_valid, _sensor_base = self._measured_force()
        self.last_measured_force = measured
        contact = (sensor_valid and measured >= self.contact_threshold and
                   abs(point_world[2] - self.table_height) <= self.contact_height_tolerance)
        if self.phase in {'MANTENER', 'TRAYECTORIA'}:
            contact = sensor_valid and measured >= self.contact_loss_threshold
        if self.phase == 'MANUAL' and contact:
            self.phase = 'MANTENER'
            self.hold_world = point_world.copy()
            self.manual_target_rotation_world = rotation_world.copy()
            self.force_integral = 0.0
            self.force_ramp_initial = float(np.clip(measured, 0.0, self.force_desired))
            self.force_ramp_start_wall = now
            self.phase_start_wall = now
            self._status(f'CONTACTO: cambia Z a fuerza; bucle {self.strategy}')
        target_ref_world = point_world.copy()
        commanded_force = 0.0
        force_error = self.force_desired - measured
        force_vector_world = np.zeros(3)
        tangential_force_world = np.zeros(3)
        moment_world = np.zeros(3)

        if self.phase == 'MANUAL' and self.manual_target_world is not None:
            if self.manual_reference_world is None:
                self.manual_reference_world = point_world.copy()
            if self.manual_reference_rotation_world is None:
                self.manual_reference_rotation_world = rotation_world.copy()
            position_delta = self.manual_target_world - self.manual_reference_world
            position_distance = float(np.linalg.norm(position_delta))
            position_step = self.manual_linear_speed * dt
            if position_distance > position_step > 0.0:
                self.manual_reference_world += position_delta * (position_step / position_distance)
            else:
                self.manual_reference_world = self.manual_target_world.copy()
            rotation_delta = self._rotation_error(
                self.manual_target_rotation_world, self.manual_reference_rotation_world)
            rotation_distance = float(np.linalg.norm(rotation_delta))
            rotation_step = self.manual_angular_speed * dt
            if rotation_distance > rotation_step > 0.0:
                rotation_delta *= rotation_step / rotation_distance
            self.manual_reference_rotation_world = (
                self._rotation_from_vector(rotation_delta) @ self.manual_reference_rotation_world)
            target_ref_world = self.manual_reference_world.copy()
            cartesian_force_world = self.position_kp * (target_ref_world - point_world) - (
                self.position_kd * velocity_world)
            tangential_force_world = cartesian_force_world
            if self.manual_reference_rotation_world is not None:
                orientation_error = self._rotation_error(rotation_world, self.manual_reference_rotation_world)
                moment_world = -self.orientation_kp * orientation_error - (
                    self.orientation_kd * angular_velocity_world)
        elif self.phase == 'APROXIMACION' and self.target_world is not None:
            if now - self.phase_start_wall > self.approach_timeout:
                self.phase = 'ERROR'
                self._status('ERROR: no se alcanzó el punto de aproximación dentro del tiempo límite')
            else:
                target_ref_world = self.target_world + np.array([0.0, 0.0, self.clearance])
            if self.phase == 'APROXIMACION' and np.linalg.norm(target_ref_world - point_world) <= self.position_tolerance:
                self.phase = 'BUSQUEDA'
                self.phase_start_wall = now
                self._status('BUSQUEDA: descenso normal lento hasta detectar contacto')
        elif self.phase == 'BUSQUEDA' and self.target_world is not None:
            elapsed = max(0.0, now - self.phase_start_wall)
            if elapsed > self.seek_timeout:
                self.phase = 'ERROR'
                self._status('ERROR: no se detectó contacto dentro del tiempo límite')
            else:
                target_ref_world = self.target_world + np.array([0.0, 0.0, max(0.0, self.clearance - self.seek_speed * elapsed)])
            if self.phase == 'BUSQUEDA' and contact:
                self.phase = 'MANTENER'
                self.hold_world = point_world.copy()
                self.force_integral = 0.0
                self.phase_start_wall = now
                self._status(f'CONTACTO: comienza el bucle {self.strategy}')
        if self.phase in {'MANTENER', 'TRAYECTORIA'} and self.hold_world is not None:
            target_ref_world = self.hold_world.copy()
            tangent_velocity = np.zeros(3)
            if self.phase == 'TRAYECTORIA' and self.line_end_world is not None:
                elapsed = now - self.phase_start_wall
                fraction = min(max(elapsed / self.line_duration, 0.0), 1.0)
                delta = self.line_end_world - self.hold_world
                target_ref_world = self.hold_world + fraction * delta
                if fraction < 1.0:
                    tangent_velocity = delta / self.line_duration
                else:
                    self.phase = 'MANTENER'
                    self.hold_world = self.line_end_world.copy()
                    self._status('TRAYECTORIA COMPLETADA: fuerza mantenida en el extremo')
            tangent_error = target_ref_world[:2] - point_world[:2]
            tangent_velocity_error = tangent_velocity[:2] - velocity_world[:2]
            tangential_force_world[:2] = (
                self.tangent_kp * tangent_error + self.tangent_kd * tangent_velocity_error)
            if self.manual_target_rotation_world is not None:
                orientation_error = self._rotation_error(rotation_world, self.manual_target_rotation_world)
                moment_world = -self.orientation_kp * orientation_error - (
                    self.orientation_kd * angular_velocity_world)
            force_scale = min(max((now - self.force_ramp_start_wall) / self.force_ramp_duration, 0.0), 1.0)
            force_reference = self.force_ramp_initial + (
                self.force_desired - self.force_ramp_initial) * force_scale
            force_error = force_reference - measured
            if self.strategy == 'cerrado':
                unsaturated = (force_reference + self.force_kp * force_error +
                               self.force_ki * self.force_integral)
                commanded_force = float(np.clip(unsaturated, 0.0, self.max_force))
                can_integrate = (
                    0.0 < unsaturated < self.max_force or
                    (unsaturated >= self.max_force and force_error < 0.0) or
                    (unsaturated <= 0.0 and force_error > 0.0)
                )
                if can_integrate:
                    self.force_integral = float(np.clip(
                        self.force_integral + force_error * dt,
                        -self.integral_limit, self.integral_limit))
            else:
                commanded_force = force_reference
            # F_d se define como la magnitud de compresión que el efector ejerce
            # hacia abajo; la fuerza normal va opuesta a la normal saliente.
            force_vector_world[2] = -commanded_force
            if not contact:
                self.contact_loss_count += 1
                if self.contact_loss_count >= 5:
                    self.phase = 'ERROR'
                    self._status('ERROR: se perdió el contacto; esfuerzo retirado')
            else:
                self.contact_loss_count = 0
        elif self.phase == 'ESPERA':
            # Compensar gravedad mantiene el brazo en reposo a la espera de una orden.
            target_ref_world = point_world.copy()

        # Aproximación y búsqueda: control cartesiano de posición de baja velocidad.
        if self.phase in {'APROXIMACION', 'BUSQUEDA'}:
            error_world = target_ref_world - point_world
            desired_velocity_world = np.array([0.0, 0.0, -self.seek_speed]) if self.phase == 'BUSQUEDA' else np.zeros(3)
            cartesian_force_world = self.position_kp * error_world + self.position_kd * (
                desired_velocity_world - velocity_world)
            tangential_force_world = cartesian_force_world

        force_base = world_rotation.T @ (force_vector_world + tangential_force_world)
        moment_base = world_rotation.T @ moment_world
        task_wrench_base = np.concatenate((force_base, moment_base))
        gravity = self.model.inverse_dynamics(
            dict(zip(self.joint_names, q)),
            dict.fromkeys(self.joint_names, 0.0),
            dict.fromkeys(self.joint_names, 0.0), self.gravity)
        # Jv está trasladado al punto de contacto; Jw conserva la orientación del tip.
        effort_model = gravity + point_jacobian.T @ task_wrench_base
        clipped = np.clip(effort_model, -self.effort_limits, self.effort_limits)
        self.saturated = bool(np.any(np.abs(clipped - effort_model) > 1e-8))
        effort_gazebo = clipped * self.signs
        self.effort_pub.publish(Float64MultiArray(data=[float(v) for v in effort_gazebo]))
        self._publish_pose(point_world, rotation_world)
        elapsed = now - self.operation_start_wall
        self.writer.writerow([
            f'{elapsed:.6f}', self.get_parameter('robot').value, self.phase,
            self.strategy, f'{self.force_desired:.6f}', f'{measured:.6f}',
            f'{force_error:.6f}', int(sensor_valid), int(contact),
            *[f'{v:.6f}' for v in target_ref_world],
            *[f'{v:.6f}' for v in point_world],
            *[f'{v:.6f}' for v in (target_ref_world - point_world)],
            *[f'{v:.6f}' for v in clipped], int(self.saturated),
        ])
        if now - self.last_log_flush_wall >= self.log_flush_period:
            self.log_stream.flush()
            self.last_log_flush_wall = now

    def destroy_node(self):
        try:
            self.timer.cancel()
            self._safe_zero()
            self.log_stream.close()
        except Exception:
            pass
        try:
            return super().destroy_node()
        except KeyboardInterrupt:
            return False


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = ForceController()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except RuntimeError:
        # SIGINT can shut down the ROS context while a sensor subscription is
        # taking a queued message. Ignore only that shutdown race; surface
        # runtime errors that happen while the context is still active.
        if rclpy.ok():
            raise
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except KeyboardInterrupt:
                pass
        if rclpy.ok():
            rclpy.shutdown()
