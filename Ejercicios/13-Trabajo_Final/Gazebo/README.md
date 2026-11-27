# Trabajo Final: MCD desde URDF

Workspace ROS 2 para seleccionar uno de los URDF incluidos, construir la cadena articular, calcular el MCD con DH1 o DH2 y visualizar los marcos calculados.

## Contenido actual

- `src/manipulator_mcd/urdf`: descripciones y dependencias/licencias copiadas del workspace de introducción.
- `urdf_graph.py`: valida la cadena base-efector y crea vértices para joints móviles y aristas DH entre joints consecutivos.
- `dh.py`: calcula la misma cadena con DH1 o DH2 y ofrece una evaluación directa del URDF para verificar el MCD.
- `scene.py`: convierte el URDF seleccionado a SDF, añade el publicador nativo de joints de Gazebo y abre el mundo `empty` con la mesa y el robot.
- `manipulator_gz_joint_state_bridge`: convierte el mensaje `gz.msgs.Model` de Gazebo Transport a `sensor_msgs/JointState` en `/joint_states`.
- `mcd_frames`: nodo ROS 2 que lee `sensor_msgs/JointState`, calcula los marcos y publica `visualization_msgs/MarkerArray`.
- `mcd.launch.py`: abre Gazebo, inicia el puente de estados, el nodo MCD y RViz2.

Los marcadores se publican en el marco configurado `mcd_world`; su posición procede del MCD y de `base_pose`. El launch publica un transformado identidad de `world` a `mcd_world` para que RViz2 tenga un marco fijo válido. El nodo MCD no consume `/tf`, `/tf_static` ni transformaciones del URDF: calcula los sistemas de referencia con el URDF y las posiciones articulares que Gazebo publica.

## Selección del robot y de DH

En `src/manipulator_mcd/config/mcd.yaml` se selecciona `robot`. La tabla `chains` indica la base y el efector de cada descripción. `dh_convention` acepta `dh1` o `dh2`; también se puede cambiar mientras el nodo está activo:

```bash
ros2 param set /mcd_frames dh_convention dh2
```

La selección de la cadena está delimitada por `base_link` y `tip_link`. El lector informa tipos de joint no admitidos y no adivina una rama cuando la ruta no es válida.

## Requisitos y ejecución

Se necesita ROS 2 Jazzy, Gazebo Harmonic y sus bibliotecas de Gazebo Transport y Gazebo Messages.

```bash
source /ruta/al/entorno-ros-gazebo.bash
cd repo/Ejercicios/13-Trabajo_Final/Gazebo
colcon build
source install/setup.bash
ros2 launch manipulator_mcd mcd.launch.py
```

RViz2 usa `mcd_world` como marco fijo y muestra solo los ejes calculados por el nodo MCD. Gazebo muestra el modelo articulado en el mundo `empty`, con el plano de suelo y la mesa de trabajo. El sistema `JointStatePublisher` de Gazebo publica los joints por Gazebo Transport; el puente local traduce esos estados a `/joint_states`.

### Manipulación con el ratón

Gazebo carga el plugin `MouseDrag`. Con la simulación en marcha, usa `Ctrl` + clic derecho y arrastra un link para trasladarlo; usa `Ctrl` + clic izquierdo y arrastra para aplicar un giro. El movimiento ocurre mediante fuerzas y torques de la simulación, y los cambios articulares llegan a RViz2 a través de `/joint_states`.

La base de los manipuladores está unida al mundo mediante un joint fijo y se coloca sobre la mesa. La gravedad está activa y las articulaciones cambian al aplicar fuerzas a los links con `MouseDrag`.

La convención puede cambiarse en ejecución sin reiniciar Gazebo:

```bash
ros2 param set /mcd_frames dh_convention dh2
```
