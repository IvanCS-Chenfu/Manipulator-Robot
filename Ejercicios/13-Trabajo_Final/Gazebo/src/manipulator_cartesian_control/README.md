# Control cartesiano de trayectorias desde URDF

Paquete del Trabajo Final que integra una GUI cartesiana con el MCI y el control por torque calculados desde el URDF. El algoritmo obtiene el grafo, la cinemática y la dinámica a través de `manipulator_core`; la escena de Gazebo y los puentes reutilizan los paquetes del propio Trabajo Final. Se compiló y se probaron recorridos headless en SCARA RRP, UR5e y Kinova Gen3; las figuras están en `repo/Figuras/13-Trabajo_Final/control_cartesiano/`. La GUI abre y se conecta como nodo ROS 2. Los recorridos de prueba son pequeños y no certifican toda la zona de trabajo ni la equivalencia física URDF/SDF.

## Construcción

Compila primero el workspace de cinemática y dinámica del Trabajo Final. Después, desde `repo/Ejercicios/13-Trabajo_Final/Gazebo`:

```bash
colcon build --packages-up-to manipulator_cartesian_control
source install/setup.bash
```

Se requieren ROS 2 Jazzy, Gazebo Harmonic, Tkinter, NumPy, PyYAML y Matplotlib.

## Ejecución

```bash
ros2 launch manipulator_cartesian_control cartesian_control.launch.py
```

La configuración predeterminada es UR5e. Para seleccionar otro modelo incluido:

```bash
ros2 launch manipulator_cartesian_control cartesian_control.launch.py robot:=scara_rrp
ros2 launch manipulator_cartesian_control cartesian_control.launch.py robot:=kinova_gen3
```

La GUI recibe xyz en metros, roll/pitch/yaw en grados, duración y **N**, número entero de puntos de interpolación incluyendo los extremos. La trayectoria comienza en la pose medida del efector y termina en la pose objetivo. La orientación sigue el arco más corto; el perfil temporal quíntico parte y llega en reposo.

Antes de mover el brazo, el planificador resuelve el MCI DLS en las N muestras, encadenando las soluciones como semilla. Rechaza una ruta que falle convergencia, límites, continuidad, singularidades o la tolerancia de camino. La referencia articular resultante llega a 200 Hz al controlador computed-torque, que utiliza las medidas actuales y `RigidBodyDynamics.inverse_dynamics` del URDF. Se aplican los signos de Gazebo y los límites de esfuerzo configurados.

Los valores editables por robot están en `config/trajectory.yaml`; tolerancias, límites de N y de planificación están en `config/cartesian.yaml`. El launch acepta `headless:=true` para ejecutar Gazebo sin GUI y `gui:=false` para ocultar el panel de mando.

## Registros y gráficas

Se generan dos CSV por ejecución en `/tmp/manipulator_robot/`: pose cartesiana deseada/medida y error del camino, más referencias articulares, medidas y esfuerzos calculados/aplicados. Tras una ejecución:

```bash
python3 -m manipulator_cartesian_control.plot_log \
  /tmp/manipulator_robot/final_cartesian_planner_ur5e_<fecha>.csv \
  /tmp/manipulator_robot/final_cartesian_torque_ur5e_<fecha>.csv \
  --robot ur5e --output-prefix /ruta/a/repo/Figuras/13-Trabajo_Final/control_cartesiano/ur5e
```

El comando genera figuras de la pose cartesiana, los errores/desviaciones, el seguimiento articular y los esfuerzos. El registro no sustituye la comprobación de alcanzabilidad ni demuestra equivalencia física entre los parámetros del URDF y Gazebo.
