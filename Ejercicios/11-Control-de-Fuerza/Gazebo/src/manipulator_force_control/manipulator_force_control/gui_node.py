"""Panel para mover manualmente el efector y después recorrer la mesa con fuerza."""

from __future__ import annotations

import math
import tkinter as tk
from tkinter import messagebox, ttk

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray, String


class ForcePanel:
    def __init__(self) -> None:
        self.root = tk.Tk()
        self.node = Node("force_control_gui")
        self.robot = str(self.node.declare_parameter("robot", "ur5e").value)
        self.table_height = float(self.node.declare_parameter("table_height", 0.76).value)
        self.bounds = list(self.node.declare_parameter("table_bounds", [-0.55, 0.55, -0.35, 0.35]).value)
        self.max_force = float(self.node.declare_parameter("max_force", 12.0).value)
        self.target_topic = str(self.node.declare_parameter("target_topic", "/manipulator/force/ur5e/target").value)
        self.force_topic = str(self.node.declare_parameter("force_topic", "/manipulator/force/ur5e/force").value)
        self.strategy_topic = str(self.node.declare_parameter("strategy_topic", "/manipulator/force/ur5e/strategy").value)
        self.line_topic = str(self.node.declare_parameter("line_topic", "/manipulator/force/ur5e/line").value)
        self.jog_topic = str(self.node.declare_parameter("jog_topic", "/manipulator/force/ur5e/jog").value)
        self.action_topic = str(self.node.declare_parameter("action_topic", "/manipulator/force/ur5e/action").value)
        self.pose_topic = str(self.node.declare_parameter("pose_topic", "/manipulator/force/ur5e/pose").value)
        self.status_topic = str(self.node.declare_parameter("status_topic", "/manipulator/force/ur5e/status").value)
        self.log_file = str(self.node.declare_parameter("log_file", "").value)

        self.force_pub = self.node.create_publisher(Float64, self.force_topic, 1)
        self.strategy_pub = self.node.create_publisher(String, self.strategy_topic, 1)
        self.line_pub = self.node.create_publisher(Float64MultiArray, self.line_topic, 1)
        self.jog_pub = self.node.create_publisher(Float64MultiArray, self.jog_topic, 1)
        self.action_pub = self.node.create_publisher(String, self.action_topic, 1)
        self.node.create_subscription(PoseStamped, self.pose_topic, self._on_pose, 1)
        self.node.create_subscription(String, self.status_topic, self._on_status, 1)

        self.force = tk.StringVar(value="2.0")
        self.translation_step = tk.StringVar(value="0.010")
        self.rotation_step_deg = tk.StringVar(value="5.0")
        self.x2 = tk.StringVar(value="0.050")
        self.y2 = tk.StringVar(value="0.000")
        self.duration = tk.StringVar(value="5.0")
        self.strategy = tk.StringVar(value="abierto")
        self.status = tk.StringVar(value="Conectando con el controlador…")
        self.pose = tk.StringVar(value="Herramienta [world]: —")
        self.manual_active = False
        self.current_xyz: tuple[float, float, float] | None = None
        self.closed = False
        self._build()
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.after(25, self._spin)

    def _build(self) -> None:
        self.root.title(f"Control de fuerza · {self.robot}")
        # La etapa de línea forma parte del flujo principal y debe quedar
        # visible al abrir el panel, sin depender de redimensionar la ventana.
        self.root.geometry("620x820")
        self.root.minsize(590, 800)
        main = ttk.Frame(self.root, padding=14)
        main.pack(fill="both", expand=True)

        ttk.Label(main, text=f"Robot: {self.robot} · mesa Z = {self.table_height:.3f} m",
                  font=("TkDefaultFont", 12, "bold")).pack(anchor="w")
        ttk.Label(main, textvariable=self.status, wraplength=570).pack(anchor="w", pady=(7, 2))
        ttk.Label(main, textvariable=self.pose, wraplength=570).pack(anchor="w", pady=(0, 7))

        ttk.Label(main, text="Estrategia de fuerza").pack(anchor="w")
        choices = ttk.Frame(main)
        choices.pack(anchor="w", pady=3)
        ttk.Radiobutton(choices, text="Bucle abierto · Jᵀ", value="abierto", variable=self.strategy,
                        command=self._publish_strategy).pack(side="left", padx=(0, 12))
        ttk.Radiobutton(choices, text="Bucle cerrado · sensor + PI", value="cerrado", variable=self.strategy,
                        command=self._publish_strategy).pack(side="left")

        ttk.Separator(main).pack(fill="x", pady=7)
        ttk.Label(main, text="1 · Mover manualmente hasta tocar la mesa",
                  font=("TkDefaultFont", 10, "bold")).pack(anchor="w")
        ttk.Label(main, text="Configura la fuerza y pulsa iniciar. Después usa los incrementos para orientar y mover la herramienta.",
                  wraplength=570).pack(anchor="w", pady=(2, 5))
        row = ttk.Frame(main)
        row.pack(anchor="w", fill="x", pady=2)
        self._field(row, "Fuerza normal [N]", self.force, width=9)
        self._field(row, "Paso lineal [m]", self.translation_step, width=9)
        self._field(row, "Paso angular [°]", self.rotation_step_deg, width=9)
        ttk.Button(main, text="Iniciar movimiento manual", command=self.start_manual).pack(anchor="w", pady=(3, 5))
        align = ttk.Button(main, text="Orientar eje Z de la herramienta hacia la mesa",
                           command=lambda: self._action("align_down"))
        align.pack(anchor="w", pady=(0, 5))
        if self.robot == "scara_rrp":
            align.state(["disabled"])

        jog = ttk.LabelFrame(main, text="Jog cartesiano en el marco de la mesa/world", padding=7)
        jog.pack(fill="x", pady=3)
        axes = [
            ("X", (1, 0, 0, 0, 0, 0)),
            ("Y", (0, 1, 0, 0, 0, 0)),
            ("Z", (0, 0, 1, 0, 0, 0)),
            ("Roll", (0, 0, 0, 1, 0, 0)),
            ("Pitch", (0, 0, 0, 0, 1, 0)),
            ("Yaw", (0, 0, 0, 0, 0, 1)),
        ]
        for index, (axis, basis) in enumerate(axes):
            row_index, column = divmod(index, 3)
            cell = ttk.Frame(jog)
            cell.grid(row=row_index, column=column, sticky="w", padx=5, pady=3)
            ttk.Label(cell, text=f"{axis}:", width=7).pack(side="left")
            minus = ttk.Button(cell, text="−", width=3,
                               command=lambda values=basis, sign=-1.0: self._jog(values, sign))
            minus.pack(side="left", padx=2)
            plus = ttk.Button(cell, text="+", width=3,
                              command=lambda values=basis, sign=1.0: self._jog(values, sign))
            plus.pack(side="left", padx=2)
            if self.robot == "scara_rrp" and axis in {"Roll", "Pitch", "Yaw"}:
                minus.state(["disabled"])
                plus.state(["disabled"])
        if self.robot == "scara_rrp":
            ttk.Label(jog, text="SCARA: el modelo de 3 DoF no permite controlar orientación completa.",
                      wraplength=550).grid(row=2, column=0, columnspan=3, sticky="w", padx=5, pady=(2, 0))

        ttk.Separator(main).pack(fill="x", pady=7)
        ttk.Label(main, text="2 · Recorrer una línea manteniendo la fuerza",
                  font=("TkDefaultFont", 10, "bold")).pack(anchor="w")
        ttk.Label(main, text="Al detectar contacto, Z cambia a control de fuerza; X/Y siguen la línea y la orientación alcanzada se mantiene.",
                  wraplength=570).pack(anchor="w", pady=(2, 5))
        line = ttk.Frame(main)
        line.pack(anchor="w", fill="x", pady=2)
        self._field(line, "X final [m]", self.x2, width=9)
        self._field(line, "Y final [m]", self.y2, width=9)
        self._field(line, "Duración [s]", self.duration, width=9)
        buttons = ttk.Frame(main)
        buttons.pack(anchor="w", pady=4)
        ttk.Button(buttons, text="Ejecutar línea desde el contacto", command=self.start_line).pack(side="left")
        ttk.Button(buttons, text="Parar fuerza", command=lambda: self._action("stop")).pack(side="left", padx=8)

        ttk.Separator(main).pack(fill="x", pady=7)
        ttk.Label(main, text="Cada clic aplica un incremento. El contacto requiere sensor activo y herramienta dentro de 3 cm de la altura de mesa; el jog Z tiene un límite adicional.",
                  wraplength=570).pack(anchor="w")
        ttk.Label(main, text=f"CSV: {self.log_file}", wraplength=570).pack(anchor="w", pady=(3, 0))

    @staticmethod
    def _field(parent, label: str, variable: tk.StringVar, width: int = 9) -> None:
        frame = ttk.Frame(parent)
        frame.pack(side="left", padx=(0, 8))
        ttk.Label(frame, text=label).pack(anchor="w")
        ttk.Entry(frame, textvariable=variable, width=width).pack(anchor="w")

    def _publish_strategy(self) -> None:
        self.strategy_pub.publish(String(data=self.strategy.get()))

    def _action(self, action: str) -> None:
        self.action_pub.publish(String(data=action))

    def start_manual(self) -> None:
        try:
            force = float(self.force.get())
            linear_step = float(self.translation_step.get())
            angular_step = float(self.rotation_step_deg.get())
            if not all(map(math.isfinite, (force, linear_step, angular_step))):
                raise ValueError
            if not 0.0 < force <= self.max_force or not 0.0 < linear_step <= 0.05 or not 0.0 < angular_step <= 20.0:
                raise ValueError
        except ValueError:
            messagebox.showerror("Valores no válidos", "Usa una fuerza positiva y pasos lineales/angular dentro de los límites indicados.")
            return
        self.manual_active = False
        self.force_pub.publish(Float64(data=force))
        self._publish_strategy()
        self.root.after(150, lambda: self._action("manual"))

    def _jog(self, basis: tuple[int, ...], sign: float) -> None:
        if not self.manual_active:
            return
        try:
            linear_step = float(self.translation_step.get())
            angular_step = math.radians(float(self.rotation_step_deg.get()))
            if not math.isfinite(linear_step) or not math.isfinite(angular_step):
                raise ValueError
            if not 0.0 < linear_step <= 0.05 or not 0.0 < angular_step <= math.radians(20.0):
                raise ValueError
        except ValueError:
            messagebox.showerror("Pasos no válidos", "Revisa los pasos lineal y angular.")
            return
        magnitude = linear_step if any(basis[:3]) else angular_step
        self.jog_pub.publish(Float64MultiArray(data=[sign * value * magnitude for value in basis]))

    def start_line(self) -> None:
        try:
            x2, y2, duration = float(self.x2.get()), float(self.y2.get()), float(self.duration.get())
            if not all(map(math.isfinite, (x2, y2, duration))):
                raise ValueError
            if (not self.bounds[0] <= x2 <= self.bounds[1] or
                    not self.bounds[2] <= y2 <= self.bounds[3] or duration <= 0.0):
                raise ValueError
        except ValueError:
            messagebox.showerror("Valores no válidos", "El extremo debe estar en la mesa y la duración ser positiva.")
            return
        if self.current_xyz is None:
            messagebox.showerror("Sin pose", "Espera a que el panel reciba la pose actual del efector.")
            return
        self.line_pub.publish(Float64MultiArray(
            data=[x2, y2, self.table_height, duration]))
        self.root.after(150, lambda: self._action("line"))

    def _on_status(self, message: String) -> None:
        self.status.set(message.data)
        self.manual_active = message.data.startswith("MANUAL:")
        if message.data.startswith("CONTACTO:") and self.current_xyz is not None:
            x, y, _z = self.current_xyz
            self.x2.set(f"{min(self.bounds[1], x + 0.05):.3f}")
            self.y2.set(f"{y:.3f}")

    def _on_pose(self, message: PoseStamped) -> None:
        p = message.pose.position
        self.current_xyz = (p.x, p.y, p.z)
        q = message.pose.orientation
        sinr = 2.0 * (q.w * q.x + q.y * q.z)
        cosr = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        roll = math.atan2(sinr, cosr)
        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny, cosy)
        self.pose.set(
            f"Herramienta [world]: X={p.x:+.3f}, Y={p.y:+.3f}, Z={p.z:+.3f} m · "
            f"RPY=({math.degrees(roll):+.1f}, {math.degrees(pitch):+.1f}, {math.degrees(yaw):+.1f})°")

    def _spin(self) -> None:
        if not self.closed:
            rclpy.spin_once(self.node, timeout_sec=0.0)
            self.root.after(25, self._spin)

    def close(self) -> None:
        self.closed = True
        self.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        self.root.destroy()


def main(args=None) -> None:
    rclpy.init(args=args)
    panel = ForcePanel()
    panel.root.mainloop()
