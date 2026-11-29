"""Nodo de MCD que publica marcos DH calculados, sin consumir TF del URDF."""

from __future__ import annotations

import math

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker, MarkerArray

from .dh import build_dh_chain, forward_kinematics
from manipulator_core.urdf_graph import build_kinematic_graph


class MCDFramesNode(Node):
    def __init__(self, *, parameter_overrides=None) -> None:
        super().__init__("mcd_frames", parameter_overrides=parameter_overrides)
        self.declare_parameter("robot_description", "")
        self.declare_parameter("base_link", "")
        self.declare_parameter("tip_link", "")
        self.declare_parameter("dh_convention", "dh1")
        self.declare_parameter("joint_state_topic", "/joint_states")
        self.declare_parameter("marker_topic", "/mcd/frames")
        self.declare_parameter("frame_id", "mcd_world")
        self.declare_parameter("base_pose", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.declare_parameter("axis_length", 0.12)

        description = str(self.get_parameter("robot_description").value)
        base_link = str(self.get_parameter("base_link").value)
        tip_link = str(self.get_parameter("tip_link").value)
        convention = str(self.get_parameter("dh_convention").value).lower()
        if not description:
            raise RuntimeError("Falta el parámetro robot_description con el URDF expandido")
        if not base_link or not tip_link:
            raise RuntimeError("Se deben declarar base_link y tip_link para seleccionar la cadena")
        if convention not in {"dh1", "dh2"}:
            raise RuntimeError("dh_convention debe ser 'dh1' o 'dh2'")

        self.graph = build_kinematic_graph(description, base_link, tip_link)
        self.convention = convention
        self.chain = build_dh_chain(self.graph, convention)
        pose_values = list(self.get_parameter("base_pose").value)
        if len(pose_values) != 6:
            raise RuntimeError("base_pose debe contener x, y, z, roll, pitch, yaw")
        self.base_pose = self._pose_matrix([float(value) for value in pose_values])
        self.axis_length = float(self.get_parameter("axis_length").value)
        if self.axis_length <= 0.0:
            raise RuntimeError("axis_length debe ser positivo")
        self.frame_id = str(self.get_parameter("frame_id").value)
        marker_topic = str(self.get_parameter("marker_topic").value)
        state_topic = str(self.get_parameter("joint_state_topic").value)
        self.marker_pub = self.create_publisher(MarkerArray, marker_topic, 10)
        self.subscription = self.create_subscription(JointState, state_topic, self._on_joint_state, 10)
        self.add_on_set_parameters_callback(self._on_parameters)
        self._warned_missing: set[str] = set()
        self._log_graph()
        self.get_logger().info(
            f"MCD activo con {self.convention.upper()}; esperando estados en {state_topic}. "
            f"Los marcadores usan el marco configurado {self.frame_id!r}, sin suscribirse a TF."
        )

    @staticmethod
    def _pose_matrix(values: list[float]) -> np.ndarray:
        x, y, z, roll, pitch, yaw = values
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)
        result = np.eye(4)
        result[:3, :3] = np.array(
            [
                [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                [-sp, cp * sr, cp * cr],
            ],
            dtype=float,
        )
        result[:3, 3] = [x, y, z]
        return result

    def _log_graph(self) -> None:
        names = ", ".join(self.graph.joint_names)
        self.get_logger().info(f"Vértices del grafo articular: {names}")
        for edge in self.graph.edges:
            self.get_logger().info(
                f"Arista {edge.source_joint} -> {edge.target_joint}: "
                f"a={edge.a:.6f} m, d={edge.d:.6f} m, "
                f"alpha={edge.alpha:.6f} rad, theta0={edge.theta_offset:.6f} rad"
            )

    def _on_parameters(self, parameters) -> SetParametersResult:
        requested = next(
            (str(parameter.value).lower() for parameter in parameters if parameter.name == "dh_convention"),
            self.convention,
        )
        if requested not in {"dh1", "dh2"}:
            return SetParametersResult(successful=False, reason="Usa 'dh1' o 'dh2'")
        if requested != self.convention:
            try:
                updated_chain = build_dh_chain(self.graph, requested)
            except (ValueError, np.linalg.LinAlgError) as error:
                return SetParametersResult(successful=False, reason=str(error))
            self.chain = updated_chain
            self.convention = requested
            self.get_logger().info(f"Convención MCD cambiada a {requested.upper()}")
        return SetParametersResult(successful=True)

    def _on_joint_state(self, message: JointState) -> None:
        if len(message.name) != len(message.position):
            self.get_logger().warning("JointState descartado: name y position tienen longitudes distintas")
            return
        state = dict(zip(message.name, message.position))
        missing = set(self.graph.joint_names) - state.keys()
        if missing:
            key = ",".join(sorted(missing))
            if key not in self._warned_missing:
                self.get_logger().warning(f"Esperando posiciones para los joints: {key}")
                self._warned_missing.add(key)
            return
        result = forward_kinematics(self.chain, state)
        self.marker_pub.publish(self._markers(result.frames_in_base, result.end_effector_in_base))

    def _markers(self, frames: tuple[np.ndarray, ...], end_effector: np.ndarray) -> MarkerArray:
        all_frames = [*frames, end_effector]
        labels = [f"F{index}" for index in range(len(frames))] + ["E"]
        message = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        colors = ((1.0, 0.1, 0.1), (0.1, 0.8, 0.2), (0.1, 0.3, 1.0))
        for frame_index, (frame, label) in enumerate(zip(all_frames, labels)):
            world_frame = self.base_pose @ frame
            origin = world_frame[:3, 3]
            for axis_index, (axis, color) in enumerate(zip(range(3), colors)):
                endpoint = origin + world_frame[:3, axis] * self.axis_length
                marker = Marker()
                marker.header.frame_id = self.frame_id
                marker.header.stamp = stamp
                marker.ns = "mcd_axes"
                marker.id = frame_index * 3 + axis_index
                marker.type = Marker.ARROW
                marker.action = Marker.ADD
                marker.scale.x = 0.006
                marker.scale.y = 0.016
                marker.scale.z = 0.024
                marker.color.r, marker.color.g, marker.color.b = color
                marker.color.a = 1.0
                marker.points = [
                    Point(x=float(origin[0]), y=float(origin[1]), z=float(origin[2])),
                    Point(x=float(endpoint[0]), y=float(endpoint[1]), z=float(endpoint[2])),
                ]
                marker.lifetime = Duration(sec=0, nanosec=0)
                message.markers.append(marker)

            text = Marker()
            text.header.frame_id = self.frame_id
            text.header.stamp = stamp
            text.ns = "mcd_labels"
            text.id = frame_index
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position = Point(x=float(origin[0]), y=float(origin[1]), z=float(origin[2] + 0.025))
            text.pose.orientation.w = 1.0
            text.scale.z = 0.035
            text.color.r = text.color.g = text.color.b = 0.05
            text.color.a = 1.0
            text.text = label
            text.lifetime = Duration(sec=0, nanosec=0)
            message.markers.append(text)
        return message


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MCDFramesNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
