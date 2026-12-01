"""GUI Tkinter para elegir un destino articular y su duración."""

from __future__ import annotations

import math
import threading
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64MultiArray, String


class TrajectoryGui(Node):
    def __init__(self) -> None:
        super().__init__("joint_trajectory_gui")
        self.declare_parameter("robot", "ur5e")
        self.declare_parameter("joint_names", [""])
        self.declare_parameter("joint_types", [""])
        self.declare_parameter("lower_limits", [0.0])
        self.declare_parameter("upper_limits", [1.0])
        self.declare_parameter("initial_positions", [0.0])
        self.declare_parameter("joint_state_topic", "/joint_states")
        self.declare_parameter("target_topic", "/manipulator/trajectory/joint_target")
        self.declare_parameter("stop_topic", "/manipulator/trajectory/stop")
        self.declare_parameter("status_topic", "/manipulator/trajectory/status")
        self.joint_names = tuple(str(value) for value in self.get_parameter("joint_names").value)
        self.joint_types = tuple(str(value) for value in self.get_parameter("joint_types").value)
        self.lower = tuple(float(value) for value in self.get_parameter("lower_limits").value)
        self.upper = tuple(float(value) for value in self.get_parameter("upper_limits").value)
        self.initial = tuple(float(value) for value in self.get_parameter("initial_positions").value)
        dof = len(self.joint_names)
        if not dof or any(len(values) != dof for values in
                           (self.joint_types, self.lower, self.upper, self.initial)):
            raise RuntimeError("La GUI necesita nombres, tipos, límites e inicio por joint")

        self.lock = threading.Lock()
        self.current = None
        self.status = "Esperando el primer estado articular de Gazebo."
        self.target_publisher = self.create_publisher(
            Float64MultiArray, str(self.get_parameter("target_topic").value), 10)
        self.stop_publisher = self.create_publisher(
            Empty, str(self.get_parameter("stop_topic").value), 10)
        self.create_subscription(
            JointState, str(self.get_parameter("joint_state_topic").value),
            self._on_state, 10)
        self.create_subscription(
            String, str(self.get_parameter("status_topic").value), self._on_status, 10)

        self.root = tk.Tk()
        self.root.title(f"Control articular — {self.get_parameter('robot').value}")
        self.root.minsize(720, 260 + 70 * dof)
        self.scales: list[tk.Scale] = []
        self.current_labels: list[ttk.Label] = []
        self.target_labels: list[ttk.Label] = []
        self.root.protocol("WM_DELETE_WINDOW", self._close)

        heading = ttk.Label(
            self.root,
            text=f"Trayectoria cúbica por torque · {self.get_parameter('robot').value}",
            font=("TkDefaultFont", 14, "bold"),
        )
        heading.grid(row=0, column=0, columnspan=4, sticky="w", padx=12, pady=(12, 4))
        ttk.Label(self.root, text="Articulación").grid(row=1, column=0, sticky="w", padx=12)
        ttk.Label(self.root, text="Medida actual").grid(row=1, column=1, sticky="w", padx=8)
        ttk.Label(self.root, text="Destino").grid(row=1, column=2, sticky="w", padx=8)

        for index, name in enumerate(self.joint_names):
            row = index + 2
            kind = self.joint_types[index]
            angular = kind in {"revolute", "continuous"}
            factor = 180.0 / math.pi if angular else 1.0
            unit = "°" if angular else "m"
            lower = self.lower[index] * factor
            upper = self.upper[index] * factor
            resolution = 1.0 if angular else max((upper - lower) / 1000.0, 0.001)
            target = tk.DoubleVar(value=self.initial[index] * factor)
            ttk.Label(self.root, text=f"{name} ({unit})").grid(
                row=row, column=0, sticky="w", padx=12, pady=3)
            current_label = ttk.Label(self.root, text="—")
            current_label.grid(row=row, column=1, sticky="w", padx=8)
            self.current_labels.append(current_label)
            target_label = ttk.Label(self.root, text=f"{target.get():.2f} {unit}")
            target_label.grid(row=row, column=3, sticky="e", padx=12)
            self.target_labels.append(target_label)
            scale = tk.Scale(
                self.root, variable=target, from_=lower, to=upper,
                orient=tk.HORIZONTAL, resolution=resolution, showvalue=False,
                length=400,
                command=lambda value, i=index, u=unit: self._update_target(i, u, value),
            )
            scale.grid(row=row, column=2, sticky="ew", padx=8)
            self.scales.append(scale)

        duration_row = dof + 2
        ttk.Label(self.root, text="Duración (s)").grid(
            row=duration_row, column=0, sticky="w", padx=12, pady=(8, 3))
        self.duration = tk.DoubleVar(value=5.0)
        self.duration_scale = tk.Scale(
            self.root, variable=self.duration, from_=0.5, to=20.0,
            resolution=0.1, orient=tk.HORIZONTAL, showvalue=True, length=400,
        )
        self.duration_scale.grid(row=duration_row, column=1, columnspan=2, sticky="ew", padx=8)
        controls = ttk.Frame(self.root)
        controls.grid(row=duration_row + 1, column=0, columnspan=4, sticky="ew", padx=12, pady=8)
        ttk.Button(controls, text="Ejecutar trayectoria", command=self._execute).pack(side=tk.LEFT)
        ttk.Button(controls, text="Detener y sostener", command=self._stop).pack(
            side=tk.LEFT, padx=(8, 0))
        self.status_label = ttk.Label(self.root, text=self.status, wraplength=680)
        self.status_label.grid(row=duration_row + 2, column=0, columnspan=4,
                               sticky="w", padx=12, pady=(0, 10))
        self.root.columnconfigure(2, weight=1)
        self.root.after(100, self._refresh)

    def _on_state(self, message: JointState) -> None:
        if len(message.name) != len(message.position):
            return
        values = dict(zip(message.name, message.position))
        if all(name in values for name in self.joint_names):
            with self.lock:
                self.current = [float(values[name]) for name in self.joint_names]

    def _on_status(self, message: String) -> None:
        with self.lock:
            self.status = message.data

    def _update_target(self, index: int, unit: str, value: str) -> None:
        self.target_labels[index].configure(text=f"{float(value):.2f} {unit}")

    def _execute(self) -> None:
        message = Float64MultiArray()
        targets = []
        for index, scale in enumerate(self.scales):
            value = float(scale.get())
            if self.joint_types[index] in {"revolute", "continuous"}:
                value *= math.pi / 180.0
            targets.append(value)
        message.data = [float(self.duration.get()), *targets]
        self.target_publisher.publish(message)

    def _stop(self) -> None:
        self.stop_publisher.publish(Empty())

    def _refresh(self) -> None:
        with self.lock:
            current = None if self.current is None else list(self.current)
            status = self.status
        if current is not None:
            for index, value in enumerate(current):
                angular = self.joint_types[index] in {"revolute", "continuous"}
                shown = math.degrees(value) if angular else value
                unit = "°" if angular else "m"
                self.current_labels[index].configure(text=f"{shown:.2f} {unit}")
        self.status_label.configure(text=status)
        self.root.after(100, self._refresh)

    def _close(self) -> None:
        self.root.quit()
        self.root.destroy()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TrajectoryGui()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    ros_thread = threading.Thread(target=executor.spin, daemon=True)
    ros_thread.start()
    try:
        node.root.mainloop()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
