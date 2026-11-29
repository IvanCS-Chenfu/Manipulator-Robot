"""Publica el Jacobiano geométrico asociado al estado articular actual."""

from __future__ import annotations

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, MultiArrayDimension

from manipulator_core.jacobian import geometric_jacobian
from manipulator_core.urdf_graph import build_kinematic_graph


class JacobianNode(Node):
    def __init__(self, *, parameter_overrides=None) -> None:
        super().__init__("jacobian", parameter_overrides=parameter_overrides)
        self.declare_parameter("robot_description", "")
        self.declare_parameter("base_link", "")
        self.declare_parameter("tip_link", "")
        self.declare_parameter("joint_state_topic", "/joint_states")
        self.declare_parameter("jacobian_topic", "/manipulator/jacobian")

        description = str(self.get_parameter("robot_description").value)
        base_link = str(self.get_parameter("base_link").value)
        tip_link = str(self.get_parameter("tip_link").value)
        if not description:
            raise RuntimeError("Falta robot_description con el URDF expandido")
        if not base_link or not tip_link:
            raise RuntimeError("Se deben declarar base_link y tip_link para seleccionar la cadena")

        self.graph = build_kinematic_graph(description, base_link, tip_link)
        self.base_link = base_link
        self.joint_names = self.graph.joint_names
        state_topic = str(self.get_parameter("joint_state_topic").value)
        jacobian_topic = str(self.get_parameter("jacobian_topic").value)
        self.publisher = self.create_publisher(Float64MultiArray, jacobian_topic, 10)
        self.subscription = self.create_subscription(JointState, state_topic, self._on_joint_state, 10)
        self._warned_missing: set[str] = set()
        self._published_first_jacobian = False
        self.get_logger().info(
            f"Jacobiano geométrico 6×{len(self.joint_names)} en {base_link}; "
            f"filas [vx, vy, vz, wx, wy, wz], columnas {', '.join(self.joint_names)}. "
            f"Publicando en {jacobian_topic} desde {state_topic}."
        )

    def _on_joint_state(self, message: JointState) -> None:
        if len(message.name) != len(message.position):
            self.get_logger().warning("JointState descartado: name y position tienen longitudes distintas")
            return
        positions = dict(zip(message.name, message.position))
        missing = set(self.joint_names) - positions.keys()
        if missing:
            key = ",".join(sorted(missing))
            if key not in self._warned_missing:
                self.get_logger().warning(f"Esperando posiciones para los joints: {key}")
                self._warned_missing.add(key)
            return

        try:
            result = geometric_jacobian(self.graph, positions)
        except (KeyError, ValueError, np.linalg.LinAlgError) as error:
            self.get_logger().error(f"No se pudo calcular el Jacobiano: {error}")
            return

        rows, columns = result.matrix.shape
        output = Float64MultiArray()
        output.layout.dim = [
            MultiArrayDimension(
                label=f"twist_{self.base_link}:[vx,vy,vz,wx,wy,wz]",
                size=rows,
                stride=rows * columns,
            ),
            MultiArrayDimension(
                label="joints:" + ",".join(result.joint_names),
                size=columns,
                stride=columns,
            ),
        ]
        output.layout.data_offset = 0
        output.data = result.matrix.reshape(-1, order="C").tolist()
        self.publisher.publish(output)
        if not self._published_first_jacobian:
            self.get_logger().info(
                f"Primer Jacobiano publicado: matriz {rows}×{columns} con los estados recibidos."
            )
            self._published_first_jacobian = True


def main(args=None) -> None:
    rclpy.init(args=args)
    node = JacobianNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
