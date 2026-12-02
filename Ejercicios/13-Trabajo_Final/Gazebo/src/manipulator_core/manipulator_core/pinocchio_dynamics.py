"""Backend Pinocchio con el mismo contrato que ``RigidBodyDynamics``."""

from __future__ import annotations

import os
import site

import numpy as np

from .dynamics import RigidBodyDynamics


def _load_pinocchio():
    """Carga Pinocchio, incluyendo el wheel opcional instalado en un venv."""
    for path in os.environ.get("PINOCCHIO_PYTHON_SITES", "").split(os.pathsep):
        if path:
            site.addsitedir(path)
    try:
        import pinocchio as pin
    except ImportError as error:
        raise RuntimeError(
            "No se pudo importar Pinocchio. Instala el paquete ROS correspondiente o "
            "configura PINOCCHIO_PYTHON_SITES según el README del apartado 12."
        ) from error
    return pin


class PinocchioRigidBodyDynamics:
    """Calcula RNEA con Pinocchio y conserva el damping viscoso del URDF.

    Las posiciones, velocidades, aceleraciones, nombres de joint y gravedad tienen
    el mismo contrato que ``RigidBodyDynamics.inverse_dynamics``. Pinocchio expresa
    la gravedad respecto a su raíz URDF, por lo que se transforma desde ``base_link``.
    """

    def __init__(self, urdf_xml: str, base_link: str, tip_link: str) -> None:
        self.pin = _load_pinocchio()
        try:
            self.model = self.pin.buildModelFromXML(urdf_xml)
        except Exception as error:
            raise RuntimeError(f"Pinocchio no pudo cargar el URDF expandido: {error}") from error
        self.data = self.model.createData()
        self._damping_model = RigidBodyDynamics(urdf_xml, base_link, tip_link)
        self.joint_names = tuple(self._damping_model.joint_names)
        self.joint_ids: dict[str, int] = {}
        for name in self.joint_names:
            joint_id = self.model.getJointId(name)
            if joint_id == 0 or joint_id >= self.model.njoints:
                raise ValueError(f"Pinocchio no contiene el joint {name!r}")
            joint = self.model.joints[joint_id]
            if joint.nv != 1:
                raise ValueError(f"El joint {name!r} no es una articulación escalar")
            self.joint_ids[name] = joint_id

        model_joint_names = tuple(self.model.names[1:])
        if set(model_joint_names) != set(self.joint_names):
            raise ValueError(
                "Los joints móviles del URDF no coinciden con la cadena base-efector; "
                f"sobrantes={sorted(set(model_joint_names) - set(self.joint_names))}, "
                f"ausentes={sorted(set(self.joint_names) - set(model_joint_names))}"
            )
        self.velocity_indices = [self.model.joints[self.joint_ids[name]].idx_v
                                 for name in self.joint_names]
        frame_id = self.model.getFrameId(base_link)
        if frame_id >= len(self.model.frames) or self.model.frames[frame_id].name != base_link:
            raise ValueError(f"Pinocchio no contiene el frame base {base_link!r}")
        self.base_frame_id = frame_id

    def inverse_dynamics(self, positions: dict[str, float], velocities: dict[str, float],
                         accelerations: dict[str, float],
                         gravity: tuple[float, float, float] = (0.0, 0.0, -9.81)) -> np.ndarray:
        q_values, qd_values, qdd_values = self._damping_model._state_arrays(
            positions, velocities, accelerations)
        gravity_base = np.asarray(gravity, dtype=float)
        if gravity_base.shape != (3,) or not np.all(np.isfinite(gravity_base)):
            raise ValueError("gravity debe contener tres componentes finitas expresadas en base_link")

        tangent_position = np.zeros(self.model.nv)
        q_dot = np.zeros(self.model.nv)
        q_ddot = np.zeros(self.model.nv)
        for index, name in enumerate(self.joint_names):
            velocity_index = self.model.joints[self.joint_ids[name]].idx_v
            tangent_position[velocity_index] = q_values[index]
            q_dot[velocity_index] = qd_values[index]
            q_ddot[velocity_index] = qdd_values[index]
        q = self.pin.integrate(self.model, self.pin.neutral(self.model), tangent_position)

        self.pin.forwardKinematics(self.model, self.data, q)
        self.pin.updateFramePlacements(self.model, self.data)
        base_in_root = self.data.oMf[self.base_frame_id]
        gravity_root = base_in_root.rotation @ gravity_base
        self.model.gravity = self.pin.Motion(gravity_root, np.zeros(3))
        rnea = self.pin.rnea(self.model, self.data, q, q_dot, q_ddot)
        effort = rnea[self.velocity_indices]
        return effort + self._damping_model.damping_matrix @ qd_values
