"""GUI Tkinter para configurar una pose cartesiana, duración y N de la ruta."""

from __future__ import annotations

import math
import threading
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Empty, Float64MultiArray, String


class FinalCartesianTrajectoryGui(Node):
    def __init__(self) -> None:
        super().__init__("final_cartesian_trajectory_gui")
        self.declare_parameter("robot", "ur5e")
        self.declare_parameter("target_topic", "/manipulator/final_cartesian_control/target")
        self.declare_parameter("current_pose_topic", "/manipulator/final_cartesian_control/current_pose")
        self.declare_parameter("stop_topic", "/manipulator/final_cartesian_control/stop")
        self.declare_parameter("status_topic", "/manipulator/final_cartesian_control/status")
        self.declare_parameter("default_points", 101)
        self.declare_parameter("minimum_points", 2)
        self.declare_parameter("maximum_points", 1001)
        self.robot = str(self.get_parameter("robot").value)
        self.minimum_points = int(self.get_parameter("minimum_points").value)
        self.maximum_points = int(self.get_parameter("maximum_points").value)
        self.target_dirty = False
        self.updating_target = False
        self.state_lock = threading.Lock()
        self.current_pose: list[float] | None = None
        self.status = "Esperando el estado articular y la pose actual de Gazebo."

        self.target_pub = self.create_publisher(
            Float64MultiArray, str(self.get_parameter("target_topic").value), 10)
        self.stop_pub = self.create_publisher(Empty, str(self.get_parameter("stop_topic").value), 10)
        self.create_subscription(
            Float64MultiArray, str(self.get_parameter("current_pose_topic").value),
            self._on_current_pose, 1)
        self.create_subscription(
            String, str(self.get_parameter("status_topic").value), self._on_status, 10)

        self.root = tk.Tk()
        self.root.title(f"Trabajo Final: control cartesiano — {self.robot}")
        self.root.minsize(580, 390)
        self.root.protocol("WM_DELETE_WINDOW", self._close)
        ttk.Label(
            self.root, text=f"Trayectoria cartesiana por torque · {self.robot}",
            font=("TkDefaultFont", 14, "bold"),
        ).grid(row=0, column=0, columnspan=4, sticky="w", padx=12, pady=(12, 8))
        ttk.Label(self.root, text="Coordenada").grid(row=1, column=0, sticky="w", padx=12)
        ttk.Label(self.root, text="Medida actual").grid(row=1, column=1, sticky="w", padx=8)
        ttk.Label(self.root, text="Destino").grid(row=1, column=2, sticky="w", padx=8)
        self.current_labels: list[ttk.Label] = []
        self.target_vars: list[tk.StringVar] = []
        fields = (("x", "m", False), ("y", "m", False), ("z", "m", False),
                  ("roll", "°", True), ("pitch", "°", True), ("yaw", "°", True))
        for index, (name, unit, angular) in enumerate(fields, start=2):
            ttk.Label(self.root, text=f"{name} ({unit})").grid(
                row=index, column=0, sticky="w", padx=12, pady=4)
            current = ttk.Label(self.root, text="—")
            current.grid(row=index, column=1, sticky="w", padx=8)
            self.current_labels.append(current)
            variable = tk.StringVar(value="0.0")
            variable.trace_add("write", self._mark_target_edited)
            entry = ttk.Entry(self.root, textvariable=variable, width=16)
            entry.grid(row=index, column=2, sticky="w", padx=8, pady=4)
            self.target_vars.append(variable)

        duration_row = 8
        ttk.Label(self.root, text="Duración (s)").grid(
            row=duration_row, column=0, sticky="w", padx=12, pady=(10, 4))
        self.duration_var = tk.StringVar(value="5.0")
        ttk.Entry(self.root, textvariable=self.duration_var, width=16).grid(
            row=duration_row, column=2, sticky="w", padx=8, pady=(10, 4))
        ttk.Label(self.root, text="N puntos de interpolación").grid(
            row=duration_row + 1, column=0, sticky="w", padx=12, pady=4)
        self.points_var = tk.IntVar(value=int(self.get_parameter("default_points").value))
        self.points_spinbox = ttk.Spinbox(
            self.root, from_=self.minimum_points, to=self.maximum_points,
            increment=1, textvariable=self.points_var, width=14,
        )
        self.points_spinbox.grid(row=duration_row + 1, column=2, sticky="w", padx=8, pady=4)
        ttk.Label(
            self.root, text=f"N incluye los extremos; rango {self.minimum_points}–{self.maximum_points}.",
        ).grid(row=duration_row + 1, column=3, sticky="w", padx=4)

        buttons = ttk.Frame(self.root)
        buttons.grid(row=duration_row + 2, column=0, columnspan=4,
                     sticky="w", padx=12, pady=(10, 6))
        ttk.Button(buttons, text="Calcular y ejecutar", command=self._execute).pack(side=tk.LEFT)
        ttk.Button(buttons, text="Detener y sostener", command=self._stop).pack(
            side=tk.LEFT, padx=(8, 0))
        self.status_label = ttk.Label(self.root, text=self.status, wraplength=540)
        self.status_label.grid(row=duration_row + 3, column=0, columnspan=4,
                               sticky="w", padx=12, pady=(2, 12))
        self.root.after(100, self._refresh)

    def _mark_target_edited(self, *_args) -> None:
        if not self.updating_target:
            self.target_dirty = True

    def _on_current_pose(self, message: Float64MultiArray) -> None:
        if len(message.data) != 6 or not all(math.isfinite(value) for value in message.data):
            return
        values = [float(value) for value in message.data]
        with self.state_lock:
            self.current_pose = values

    def _on_status(self, message: String) -> None:
        with self.state_lock:
            self.status = message.data

    def _execute(self) -> None:
        try:
            values = [float(variable.get()) for variable in self.target_vars]
            duration = float(self.duration_var.get())
            point_count = int(self.points_var.get())
            if not all(math.isfinite(value) for value in (*values, duration)):
                raise ValueError("Todos los valores deben ser finitos.")
            if duration <= 0.0:
                raise ValueError("La duración debe ser positiva.")
            if point_count < self.minimum_points or point_count > self.maximum_points:
                raise ValueError(
                    f"N debe estar entre {self.minimum_points} y {self.maximum_points}.")
        except (ValueError, tk.TclError) as error:
            with self.state_lock:
                self.status = f"Entrada no válida: {error}"
            return
        pose = values.copy()
        pose[3:] = [math.radians(value) for value in pose[3:]]
        command = Float64MultiArray()
        command.data = [duration, float(point_count), *pose]
        self.target_pub.publish(command)
        self.target_dirty = True

    def _stop(self) -> None:
        self.stop_pub.publish(Empty())

    def _refresh(self) -> None:
        with self.state_lock:
            current_pose = None if self.current_pose is None else list(self.current_pose)
            status = self.status
        if current_pose is not None:
            shown = current_pose[:3] + [math.degrees(value) for value in current_pose[3:]]
            units = ("m", "m", "m", "°", "°", "°")
            for label, value, unit in zip(self.current_labels, shown, units):
                label.configure(text=f"{value:.3f} {unit}")
            if not self.target_dirty:
                self.updating_target = True
                try:
                    for variable, value in zip(self.target_vars, shown):
                        variable.set(f"{value:.3f}")
                finally:
                    self.updating_target = False
        self.status_label.configure(text=status)
        self.root.after(100, self._refresh)

    def _close(self) -> None:
        self.root.quit()
        self.root.destroy()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FinalCartesianTrajectoryGui()
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def spin_ros() -> None:
        try:
            executor.spin()
        except ExternalShutdownException:
            pass
        except Exception as error:
            # SIGINT can invalidate the context before the executor thread wakes.
            if rclpy.ok() or type(error).__name__ != "RCLError":
                raise

    ros_thread = threading.Thread(target=spin_ros, daemon=True)
    ros_thread.start()
    try:
        node.root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        ros_thread.join(timeout=1.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
