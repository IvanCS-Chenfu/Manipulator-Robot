"""Servicio ROS 2 que evalúa M(q), c(q,q_dot), g(q) y tau."""

from __future__ import annotations

import numpy as np
import rclpy
from manipulator_dynamics_interfaces.srv import ComputeDynamics
from rclpy.node import Node

from manipulator_core.dynamics import RigidBodyDynamics


class DynamicsNode(Node):
    def __init__(self) -> None:
        super().__init__("dynamics")
        self.declare_parameter("robot_description", "")
        self.declare_parameter("base_link", "")
        self.declare_parameter("tip_link", "")
        self.declare_parameter("service_name", "/manipulator/compute_dynamics")
        self.declare_parameter("gravity_base", [0.0, 0.0, -9.81])
        description = str(self.get_parameter("robot_description").value)
        base_link = str(self.get_parameter("base_link").value)
        tip_link = str(self.get_parameter("tip_link").value)
        if not description or not base_link or not tip_link:
            raise RuntimeError("Se requieren robot_description, base_link y tip_link")
        self.model = RigidBodyDynamics(description, base_link, tip_link)
        service_name = str(self.get_parameter("service_name").value)
        self.service = self.create_service(ComputeDynamics, service_name, self._compute)
        self.get_logger().info(
            f"Modelo inicializado para {self.model.dof} joints: "
            f"{', '.join(self.model.joint_names)}. Servicio: {service_name}. "
            "No lee estados ni ordena movimiento; calcula el estado recibido en cada solicitud."
        )

    def _compute(self, request: ComputeDynamics.Request, response: ComputeDynamics.Response):
        names = list(request.joint_names)
        n = self.model.dof
        if len(set(names)) != len(names):
            response.success = False
            response.message = "joint_names contiene nombres repetidos"
            return response
        vectors = {
            "position": list(request.position),
            "velocity": list(request.velocity),
            "acceleration": list(request.acceleration),
        }
        for label, values in vectors.items():
            if len(values) != len(names):
                response.success = False
                response.message = f"{label} debe tener el mismo tamaño que joint_names"
                return response
        if len(names) != n:
            response.success = False
            response.message = f"Se esperaban {n} joints: {', '.join(self.model.joint_names)}"
            return response
        try:
            q, qd, qdd = (dict(zip(names, vectors[key])) for key in ("position", "velocity", "acceleration"))
            gravity = self.get_parameter("gravity_base").value if request.use_configured_gravity else request.gravity
            result = self.model.compute(q, qd, qdd, tuple(gravity))
        except (ValueError, KeyError, np.linalg.LinAlgError) as error:
            response.success = False
            response.message = str(error)
            return response
        response.success = True
        response.message = "Cálculo CRBA/RNEA completado"
        response.joint_names = list(result.joint_names)
        response.dof = self.model.dof
        response.mass_matrix = result.mass_matrix.reshape(-1, order="C").tolist()
        response.coriolis = result.coriolis.tolist()
        response.gravity = result.gravity.tolist()
        response.torque = result.torque.tolist()
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DynamicsNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
