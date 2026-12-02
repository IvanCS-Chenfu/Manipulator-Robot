# Control de fuerza en Gazebo

Este ejercicio compara dos estrategias para que el efector presione la mesa con una fuerza normal seleccionada y después recorra una línea recta sobre su superficie.

- **Bucle abierto en fuerza:** aplica gravedad compensada y el término `Jᵀ F_d`. El sensor registra la fuerza y el error, pero no corrige el comando.
- **Bucle cerrado en fuerza:** aplica `Jᵀ (F_d + K_p e_F + K_i ∫e_F dt)`, con saturación y anti-windup.
- En ambos casos, la posición tangencial XY se sigue mediante un PD cartesiano; por ello, “abierto/cerrado” describe únicamente el canal de fuerza.

La mesa y el sensor fuerza/par de Gazebo son simulados. El sensor se inserta en serie con la herramienta de contacto; no se necesita sensor físico en el robot real para el ejemplo de bucle abierto.

## Preparación

Desde la carpeta del ejercicio, compila este workspace después de haber compilado el workspace 13 (que aporta `manipulator_core`, la escena y los puentes compartidos):

```bash
export COLCON_PYTHON_EXECUTABLE=/usr/bin/python3
source "/home/chenfu/Instalaciones Realizadas/ROS2Jazzy/ros2-linux/ros2-linux/setup.bash"
source "/home/chenfu/Instalaciones Realizadas/GazeboHarmonic/install/local_setup.bash"
source ../../13-Trabajo_Final/Gazebo/install/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Ejecución

```bash
ros2 launch manipulator_force_control force_control.launch.py robot:=ur5e
```

En el panel, selecciona la fuerza positiva de compresión y el modo de fuerza. Pulsa **Iniciar movimiento manual**. Cada clic en los botones `+`/`−` mueve o rota la herramienta un incremento configurable en los ejes XYZ y Roll/Pitch/Yaw del marco `world`, con referencias limitadas a una velocidad segura. El botón **Orientar eje Z de la herramienta hacia la mesa** alinea el pusher en los robots con orientación completa. Acércala hasta la superficie; el contacto se acepta cuando el sensor detecta reacción dentro de la banda de altura de la mesa. Entonces el controlador pasa automáticamente de movimiento en los seis ejes disponibles a control híbrido: fuerza normal en Z, movimiento XY y mantenimiento de la orientación alcanzada. La referencia de fuerza se inicializa desde la medición del contacto y después avanza suavemente hasta la consigna.

Tras confirmar el contacto, ajusta el extremo XY y la duración y pulsa **Ejecutar línea desde el contacto**. El brazo recorre el segmento manteniendo la fuerza normal. **Parar fuerza** retira la fuerza de tarea y deja activa la compensación de gravedad. Se puede seleccionar `scara_rrp` o `kinova_gen3` con el argumento `robot`; los ejes de orientación que no existan en la cadena cinemática se deshabilitan en el panel.

Los datos se guardan en `/tmp/manipulator_robot/force_<robot>_<fecha>.csv`. El panel muestra la ruta. Para crear la figura:

```bash
python3 src/manipulator_force_control/manipulator_force_control/plot_log.py /ruta/mostrada/en/el/panel/force_ur5e_<fecha>.csv
```

## Convenciones y límites

- El marco de tarea es `world`; la fuerza positiva del panel es compresiva y apunta hacia abajo. Durante el jog, las rotaciones incrementales son alrededor de los ejes del mundo.
- Durante el acercamiento manual, el panel usa incrementos de 10 mm y 5° por defecto. Los límites de la mesa y del rango Z impiden comandos fuera de la zona segura configurada.
- La fuerza de contacto se tasea antes del descenso para retirar el peso del efector de la señal normal.
- La geometría de contacto usa fricción de deslizamiento reducida (μ = 0,2) para que la etapa de línea pueda trasladar el pusher sobre la mesa.
- La zona XY segura se configura en `config/force_control.yaml`; la superficie física mide 1.4 × 1.0 m y su cara superior está a 0.76 m.
- Si la lectura fuerza/par caduca, se detiene el esfuerzo. La simulación no sustituye un análisis de estabilidad ni permite extrapolar directamente ganancias o exactitud a hardware.
