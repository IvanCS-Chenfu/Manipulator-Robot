# Escena de Gazebo para 1. Introducción

Paquete ROS 2 `manipulator_intro`: abre una escena vacía con la mesa del TFM y uno de tres brazos (SCARA RRP, UR5e o Kinova Gen3). La selección se cambia únicamente en `config/robot.yaml`.

## Ejecutar con instalaciones locales

Se necesita ROS 2 Jazzy y Gazebo Harmonic disponibles en el equipo. No se instalan en el sistema: hay que cargar sus entornos antes de compilar y ejecutar. En la instalación local usada para preparar este paquete:

```bash
source "/home/chenfu/Instalaciones Realizadas/ROS2Jazzy/ros2-linux/ros2-linux/setup.bash"
export COLCON_PYTHON_EXECUTABLE=/usr/bin/python3
source "/home/chenfu/Instalaciones Realizadas/GazeboHarmonic/install/setup.bash"
cd Ejercicios/1-Introduccion/Gazebo
colcon build --merge-install --symlink-install
source install/setup.bash
export AMENT_PREFIX_PATH="$PWD/install:$AMENT_PREFIX_PATH"
unset COLCON_PYTHON_EXECUTABLE
ros2 launch manipulator_intro intro.launch.py
```

Para cambiar de brazo, edita el único valor del YAML:

```yaml
robot: kinova_gen3  # scara_rrp, ur5e o kinova_gen3
```

La escena y el brazo se generan en un directorio temporal. Gazebo abre pausado para mantener la postura inicial del brazo; el paquete incluye las descripciones y mallas necesarias, y una copia de la biblioteca Python Xacro con su licencia (procedente de [ros/xacro](https://github.com/ros/xacro)). Esta escena sirve para observar los robots y la mesa; todavía no incluye controladores ni articulaciones accionables.

## Modelos y licencias

Los archivos de los tres modelos se adaptaron desde `TFM/src/ejecucion/simulacion`. Se conservaron sus avisos de licencia en `license/`; las licencias de cada recurso prevalecen sobre la licencia general del paquete. La carpeta original del TFM no forma parte del paquete.
