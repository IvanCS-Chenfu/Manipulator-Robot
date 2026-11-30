"""Nodo ROS 2 de MCI DLS para la cadena URDF del Trabajo Final."""

from __future__ import annotations

from math import cos, sin
import time

import numpy as np
import rclpy
from gz.msgs10.model_pb2 import Model
from gz.transport13 import Node as GzNode
from manipulator_core.inverse_kinematics import pose_error, solve_dls
from manipulator_core.urdf_graph import build_kinematic_graph, forward_kinematics
from rclpy.node import Node
from sensor_msgs.msg import JointState


def pose_from_xyz_rpy(values: list[float]) -> np.ndarray:
    if len(values) != 6:
        raise ValueError("target_pose debe tener [x,y,z,roll,pitch,yaw]")
    x, y, z, roll, pitch, yaw = map(float, values)
    cr, sr, cp, sp, cy, sy = cos(roll), sin(roll), cos(pitch), sin(pitch), cos(yaw), sin(yaw)
    result = np.eye(4)
    result[:3, :3] = np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])
    result[:3, 3] = [x, y, z]
    return result


class InverseKinematicsNode(Node):
    def __init__(self) -> None:
        super().__init__("urdf_inverse_kinematics")
        self.declare_parameter("robot", "")
        self.declare_parameter("robot_description", "")
        self.declare_parameter("base_link", "")
        self.declare_parameter("tip_link", "")
        self.declare_parameter("target_pose", [0.0] * 6)
        self.declare_parameter("joint_state_topic", "/joint_states")
        self.declare_parameter("max_iterations", 300)
        self.declare_parameter("position_tolerance", 1e-4)
        self.declare_parameter("orientation_tolerance", 1e-3)
        self.declare_parameter("damping", 0.05)
        self.declare_parameter("orientation_scale", 0.25)
        self.declare_parameter("max_step", 0.2)
        self.declare_parameter("verification_timeout", 5.0)
        self.declare_parameter("initial_state_timeout", 15.0)

        self.robot = str(self.get_parameter("robot").value)
        description = str(self.get_parameter("robot_description").value)
        self.base_link = str(self.get_parameter("base_link").value)
        self.tip_link = str(self.get_parameter("tip_link").value)
        if not description or not self.base_link or not self.tip_link:
            raise RuntimeError("robot_description, base_link y tip_link son obligatorios")
        self.graph = build_kinematic_graph(description, self.base_link, self.tip_link)
        self.names = self.graph.joint_names
        self.target = pose_from_xyz_rpy(list(self.get_parameter("target_pose").value))
        self.state: dict[str, float] = {}
        self.result = None
        self.complete = False
        self.state_topic = str(self.get_parameter("joint_state_topic").value)
        self.timeout = float(self.get_parameter("verification_timeout").value)
        self.initial_timeout = float(self.get_parameter("initial_state_timeout").value)
        self.gz_node = GzNode()
        self.gz_topic = f"/world/empty/model/{self.robot}/mci_joint_positions"
        self.gz_publisher = self.gz_node.advertise(self.gz_topic, Model)
        if self.gz_publisher is None:
            raise RuntimeError(f"No se pudo anunciar el salto articular en {self.gz_topic}")
        self.create_subscription(JointState, self.state_topic, self._on_joint_state, 10)
        self.deadline_timer = self.create_timer(self.initial_timeout, self._on_timeout)
        self.get_logger().info(
            f"Esperando la configuración inicial de {len(self.names)} joints en {self.state_topic}; "
            f"objetivo xyz/rpy={list(self.get_parameter('target_pose').value)}"
        )

    def _on_joint_state(self, message: JointState) -> None:
        state = {name: float(value) for name, value in zip(message.name, message.position)}
        self.state.update({name: value for name, value in state.items() if name in self.names})
        if not set(self.names).issubset(self.state):
            return
        if self.result is None:
            self._solve_and_teleport()
            return
        if self.complete:
            return
        self._verify_simulation()

    def _solve_and_teleport(self) -> None:
        options = {
            "max_iterations": int(self.get_parameter("max_iterations").value),
            "position_tolerance": float(self.get_parameter("position_tolerance").value),
            "orientation_tolerance": float(self.get_parameter("orientation_tolerance").value),
            "damping": float(self.get_parameter("damping").value),
            "orientation_scale": float(self.get_parameter("orientation_scale").value),
            "max_step": float(self.get_parameter("max_step").value),
        }
        self.result = solve_dls(self.graph, self.target, self.state, **options)
        _, current_position_error, current_orientation_error = pose_error(self.target, self._fk(self.state))
        self.get_logger().info(
            f"Semilla actual: error={current_position_error:.6g} m, "
            f"{current_orientation_error:.6g} rad. MCI URDF: {self.result.status}, "
            f"{self.result.iterations} iteraciones; mejor error={self.result.position_error:.6g} m, "
            f"{self.result.orientation_error:.6g} rad. {self.result.message}"
        )
        for name, value in zip(self.result.joint_names, self.result.positions):
            self.get_logger().info(f"  {name} = {value:.9f}")

        target_message = Model()
        target_message.name = self.robot
        for name, value in zip(self.result.joint_names, self.result.positions):
            joint = target_message.joint.add()
            joint.name = name
            joint.axis1.position = float(value)
        # Gazebo puede crear el plugin de modelo unos ciclos después de la
        # primera publicación del estado. Repetir el mismo objetivo evita
        # perder la única orden durante ese arranque; el plugin mantiene luego
        # la configuración fija para la captura estática.
        published = False
        for _ in range(15):
            published = bool(self.gz_publisher.publish(target_message)) or published
            time.sleep(0.1)
        if not published:
            raise RuntimeError(f"Gazebo no aceptó el mensaje de configuración por {self.gz_topic}")
        self.get_logger().info(f"Salto articular enviado a Gazebo por {self.gz_topic}")
        self.verification_deadline = time.monotonic() + self.timeout
        self.deadline_timer.cancel()
        self.deadline_timer = self.create_timer(self.timeout, self._on_timeout)

    def _fk(self, positions: dict[str, float]) -> np.ndarray:
        return forward_kinematics(self.graph, positions)

    def _verify_simulation(self) -> None:
        actual = self._fk(self.state)
        _, position_error, orientation_error = pose_error(self.target, actual)
        position_tolerance = float(self.get_parameter("position_tolerance").value)
        orientation_tolerance = float(self.get_parameter("orientation_tolerance").value)
        if position_error <= position_tolerance and orientation_error <= orientation_tolerance:
            self.get_logger().info(
                f"ALCANZADA y verificada desde Gazebo: error={position_error:.3e} m, "
                f"{orientation_error:.3e} rad."
            )
        elif time.monotonic() >= getattr(self, "verification_deadline", float("inf")):
            self.get_logger().error(
                f"NO ALCANZADA en Gazebo: no se llegó dentro de las tolerancias. "
                f"Error residual medido={position_error:.6g} m, {orientation_error:.6g} rad. "
                "El residuo puede deberse a límites, geometría, singularidad o convergencia local; "
                "el cálculo no prueba por sí solo cuál es la causa."
            )
        else:
            return  # Gazebo todavía puede estar publicando el estado anterior al salto.
        self.complete = True
        self.deadline_timer.cancel()

    def _on_timeout(self) -> None:
        if self.result is None:
            self.get_logger().error("Timeout: no se recibieron todos los joints antes de resolver el MCI.")
        elif not self.complete:
            if set(self.names).issubset(self.state):
                actual = self._fk(self.state)
                _, position_error, orientation_error = pose_error(self.target, actual)
                self.get_logger().error(
                    f"NO ALCANZADA en Gazebo: no se llegó dentro de las tolerancias. "
                    f"Error residual medido={position_error:.6g} m, {orientation_error:.6g} rad. "
                    "El residuo puede deberse a límites, geometría, singularidad o convergencia local; "
                    "el cálculo no prueba por sí solo cuál es la causa."
                )
            else:
                self.get_logger().error("Timeout esperando verificar la configuración aplicada en Gazebo.")
        self.complete = True


def main() -> None:
    rclpy.init()
    node = InverseKinematicsNode()
    try:
        while rclpy.ok() and not node.complete:
            rclpy.spin_once(node, timeout_sec=0.1)
        # Conserva activos Gazebo, RViz y sus nodos después del cálculo único;
        # el usuario puede inspeccionar la postura y cerrar el launch con Ctrl+C.
        if rclpy.ok():
            rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
