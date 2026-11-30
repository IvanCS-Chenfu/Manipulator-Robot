"""Evalúa MCI DH1 explícita, teletransporta la solución y verifica Gazebo."""

from __future__ import annotations

from pathlib import Path
from math import atan2, cos, sin

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from gz.msgs10.model_pb2 import Model
from gz.transport13 import Node as GzNode
from rclpy.node import Node
from sensor_msgs.msg import JointState

from .kinematics import get_model
from .solvers import (
    pose_from_xyz_rpy,
    solve_iterative,
    solve_scara_geometric,
    solve_spherical_wrist_decoupled,
    solve_ur5e_analytic,
)


class MCINode(Node):
    def __init__(self) -> None:
        super().__init__("mci")
        self.declare_parameter("config", "")
        config_path = Path(str(self.get_parameter("config").value))
        if not config_path.is_file():
            raise RuntimeError("El parámetro config debe apuntar a un archivo YAML existente")
        self.config = yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
        self.robot = str(self.config.get("robot", ""))
        self.method = str(self.config.get("method", "dls")).lower()
        if self.robot not in {"scara_rrp", "ur5e", "kinova_gen3"}:
            raise RuntimeError("robot debe ser scara_rrp, ur5e o kinova_gen3")
        self.model = get_model(self.robot)
        target = pose_from_xyz_rpy(self.config["target_pose"])
        seed_cfg = self.config.get("seed", {})
        seed = {name: float(seed_cfg.get(name, 0.0)) for name in self.model.joint_names}

        def distance_to_seed(candidate) -> float:
            specs = {vertex.joint.name: vertex.joint for vertex in self.model.vertices}
            distances = []
            for name, value in zip(candidate.joint_names, candidate.positions):
                difference = float(value) - seed[name]
                if specs[name].kind in {"revolute", "continuous"}:
                    difference = atan2(sin(difference), cos(difference))
                distances.append(difference)
            return float(np.linalg.norm(distances))

        if self.method == "geometric":
            if self.robot != "scara_rrp":
                raise RuntimeError("El método geométrico cerrado implementado aquí corresponde al SCARA RRP")
            result_list = solve_scara_geometric(
                target,
                link_1=float(self.config.get("link_1", 0.25)),
                link_2=float(self.config.get("link_2", 0.25)),
                z_at_zero=float(self.config["z_at_zero"]),
                yaw_offset=float(self.config.get("yaw_offset", 0.0)),
            )
            joint_specs = {vertex.joint.name: vertex.joint for vertex in self.model.vertices}
            valid = [item for item in result_list if item.status == "converged" and all(
                (joint_specs[name].lower is None or value >= joint_specs[name].lower - 1e-9)
                and (joint_specs[name].upper is None or value <= joint_specs[name].upper + 1e-9)
                for name, value in zip(item.joint_names, item.positions)
            )]
            if not valid:
                summary = "; ".join(item.message for item in result_list)
                raise RuntimeError(
                    "El MCI geométrico no produjo una pose completa válida dentro de límites: " + summary
                )
            result = self._select_candidate(valid, distance_to_seed)
        elif self.method == "analytic":
            if self.robot != "ur5e":
                raise RuntimeError("El método analytic implementado corresponde al UR5e")
            result_list = solve_ur5e_analytic(
                self.model, target, seed,
                position_tolerance=float(self.config.get("position_tolerance", 1e-5)),
                orientation_tolerance=float(self.config.get("orientation_tolerance", 1e-5)),
            )
            valid = [item for item in result_list if item.status == "converged"]
            if not valid:
                summary = "; ".join(item.message for item in result_list)
                raise RuntimeError(f"El MCI analítico no produjo candidatas válidas: {summary}")
            result = self._select_candidate(valid, distance_to_seed)
        elif self.method in {"pinv", "dls"}:
            result = solve_iterative(
                self.model, target, seed, method=self.method,
                max_iterations=int(self.config.get("max_iterations", 250)),
                position_tolerance=float(self.config.get("position_tolerance", 1e-4)),
                orientation_tolerance=float(self.config.get("orientation_tolerance", 1e-3)),
                damping=float(self.config.get("damping", 0.05)),
                orientation_scale=float(self.config.get("orientation_scale", 0.25)),
                max_step=float(self.config.get("max_step", 0.25)),
            )
            if result.status != "converged":
                raise RuntimeError(f"MCI terminó con {result.status}: {result.message}")
        elif self.method == "decoupled":
            if self.robot != "kinova_gen3":
                raise RuntimeError("El método decoupled implementado corresponde a la muñeca esférica del Gen3")
            result = solve_spherical_wrist_decoupled(
                self.model, target, seed,
                max_iterations=int(self.config.get("max_iterations", 250)),
                position_tolerance=float(self.config.get("position_tolerance", 1e-4)),
                orientation_tolerance=float(self.config.get("orientation_tolerance", 1e-3)),
                concurrency_tolerance=float(self.config.get("concurrency_tolerance", 1e-5)),
                damping=float(self.config.get("damping", 0.05)),
                max_step=float(self.config.get("max_step", 0.25)),
            )
            if result.status != "converged":
                raise RuntimeError(f"Desacoplo MCI terminó con {result.status}: {result.message}")
        else:
            raise RuntimeError("method debe ser geometric (SCARA), analytic (UR5e), decoupled (Gen3), pinv o dls")

        self.get_logger().info(
            f"MCI {self.robot}/{self.method}: {result.status}, {len(result_list) if self.method in {'geometric','analytic'} else result.iterations} "
            f"candidatas/iteraciones; "
            f"error posición={result.position_error:.3e} m, orientación={result.orientation_error:.3e} rad; "
            + ", ".join(f"{name}={value:.6f}" for name, value in zip(result.joint_names, result.positions))
        )
        message = Model()
        message.name = self.robot
        for name, value in zip(result.joint_names, result.positions):
            joint = message.joint.add()
            joint.name = name
            joint.axis1.position = float(value)
        topic = f"/world/empty/model/{self.robot}/mci_joint_positions"
        self.gz_node = GzNode()
        publisher = self.gz_node.advertise(topic, Model)
        if publisher is None:
            raise RuntimeError(f"No se pudo anunciar la configuración articular en {topic}")
        published = False
        # Da tiempo al plugin de Gazebo a descubrir el publisher, y termina en
        # cuanto un único mensaje de salto se ha aceptado.
        import time
        time.sleep(0.5)
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and not published:
            published = bool(publisher.publish(message))
            if not published:
                time.sleep(0.05)
        if not published:
            raise RuntimeError(f"No se pudo publicar la configuración articular en {topic}")
        self.get_logger().info(f"Configuración final enviada instantáneamente a Gazebo por {topic}")
        self._verify_actual_pose(target, result, seed)

    def _verify_actual_pose(self, target, expected, seed):
        """Compara el MCD DH1 de los joints recibidos con la pose solicitada."""
        from .solvers import pose_error

        received = {}
        names = set(self.model.joint_names)
        state_topic = str(self.config.get("joint_state_topic", "/joint_states"))
        self.create_subscription(JointState, state_topic,
            lambda message: received.update({name: float(value) for name, value in zip(message.name, message.position)
                                             if name in names}), 10)
        # La teletransportación es instantánea, pero Gazebo publica el estado
        # en su siguiente ciclo de simulación.
        import time
        deadline = time.monotonic() + float(self.config.get("verification_timeout", 5.0))
        verified = False
        while time.monotonic() < deadline and not verified:
            rclpy.spin_once(self, timeout_sec=0.1)
            if names.issubset(received):
                actual = self.model.fk(received)
                _, position_error, orientation_error = pose_error(target, actual)
                position_tolerance = float(self.config.get("position_tolerance", 1e-4))
                orientation_tolerance = float(self.config.get("orientation_tolerance", 1e-3))
                self.get_logger().info(
                    f"Verificación posterior desde {state_topic}: "
                    f"error posición={position_error:.3e} m, orientación={orientation_error:.3e} rad"
                )
                verified = (position_error <= position_tolerance and
                            orientation_error <= orientation_tolerance)
                if not verified:
                    # Gazebo puede publicar una muestra anterior al salto;
                    # se esperan muestras posteriores hasta el timeout.
                    received.clear()
        if not verified:
            raise RuntimeError(
                "Gazebo no confirmó la pose objetivo dentro del tiempo y tolerancias; "
                "revise el salto y los estados articulares publicados."
            )

    def _select_candidate(self, candidates, distance_to_seed):
        """Permite elegir una rama estable por índice o por cercanía a la semilla."""
        requested = self.config.get("branch_index")
        if requested is None:
            return min(candidates, key=distance_to_seed)
        index = int(requested)
        if index < 0 or index >= len(candidates):
            raise ValueError(
                f"branch_index={index} fuera de rango; hay {len(candidates)} candidatas válidas"
            )
        return candidates[index]


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MCINode()
    try:
        # Un ciclo: calcula y publica la postura de destino, no ejecuta trayectoria.
        rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
