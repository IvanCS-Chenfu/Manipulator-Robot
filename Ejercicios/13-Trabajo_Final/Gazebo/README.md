# Trabajo Final: cinemática desde URDF

Workspace ROS 2 para seleccionar uno de los URDF incluidos, construir la cadena articular y demostrar MCD, Jacobiano y MCI en Gazebo/RViz2. El MCI ofrece soluciones geométrica, analítica cerrada o desacoplada según el brazo, además de pseudoinversa y DLS para los tres modelos.

## Contenido actual

- `src/manipulator_mcd/urdf`: descripciones y dependencias/licencias copiadas del workspace de introducción.
- `manipulator_core`: valida la cadena base-efector y comparte el grafo cinemático, el movimiento de joints y el cálculo geométrico del Jacobiano.
- `dh.py`: calcula la misma cadena con DH1 o DH2 y ofrece una evaluación directa del URDF para verificar el MCD.
- `scene.py`: convierte el URDF seleccionado a SDF, añade el publicador nativo de joints de Gazebo y abre el mundo `empty` con la mesa y el robot.
- `manipulator_gz_joint_state_bridge`: convierte el mensaje `gz.msgs.Model` de Gazebo Transport a `sensor_msgs/JointState` en `/joint_states`.
- `mcd_frames`: nodo ROS 2 que lee `sensor_msgs/JointState`, calcula los marcos y publica `visualization_msgs/MarkerArray`.
- `manipulator_jacobian`: nodo ROS 2 que calcula el Jacobiano en la configuración recibida y publica la matriz numérica `6×n` en `/manipulator/jacobian` como `std_msgs/Float64MultiArray`.
- `mcd.launch.py`: abre Gazebo e inicia el puente de estados, los nodos MCD y Jacobiano y RViz2.
- `manipulator_mci`: calcula una configuración objetivo desde un YAML por robot y método, verifica el residuo con FK y envía una orden directa de salto.
- `manipulator_gz_teleport`: sistema Gazebo que aplica y mantiene las posiciones articulares recibidas, sin crear una trayectoria.

Los marcadores se publican en el marco configurado `mcd_world`; su posición procede del MCD y de `base_pose`. El launch publica un transformado identidad de `world` a `mcd_world` para que RViz2 tenga un marco fijo válido. El nodo MCD no consume `/tf`, `/tf_static` ni transformaciones del URDF: calcula los sistemas de referencia con el URDF y las posiciones articulares que Gazebo publica.

El nodo Jacobiano comparte la cadena seleccionada y los mensajes `/joint_states`. Las filas siguen `[vx, vy, vz, wx, wy, wz]` en `base_link`; las columnas siguen el orden de joints móviles entre `base_link` y `tip_link`. Para consultar la matriz actualizada:

```bash
ros2 topic echo /manipulator/jacobian
```

## Selección del robot y de DH

En `src/manipulator_mcd/config/mcd.yaml` se selecciona `robot`. La tabla `chains` indica la base y el efector de cada descripción. `dh_convention` acepta `dh1` o `dh2`; también se puede cambiar mientras el nodo está activo:

```bash
ros2 param set /mcd_frames dh_convention dh2
```

La selección de la cadena está delimitada por `base_link` y `tip_link`. El lector informa tipos de joint no admitidos y no adivina una rama cuando la ruta no es válida.

## Requisitos y ejecución

Se necesita ROS 2 Jazzy, Gazebo Harmonic y sus bibliotecas de Gazebo Transport y Gazebo Messages.

```bash
source "/ruta/a/ROS2Jazzy/ros2-linux/ros2-linux/setup.bash"
# El directorio local de Gazebo contiene espacios; fija Python para que colcon
# pueda ejecutar correctamente su utilidad de activación.
export COLCON_PYTHON_EXECUTABLE=/usr/bin/python3
source "/ruta/a/GazeboHarmonic/install/local_setup.bash"
cd repo/Ejercicios/13-Trabajo_Final/Gazebo
colcon build --merge-install
source install/setup.bash
ros2 launch manipulator_mcd mcd.launch.py
```

El launch MCD inicia Gazebo, el puente que convierte el estado articular de Gazebo a `/joint_states`, el nodo MCD, el nodo Jacobiano y RViz2. El launch MCI inicia ese mismo flujo de observación, calcula la configuración y la teletransporta instantáneamente; sus YAML mantienen la escena estática para la captura. En `src/manipulator_mcd/config/mcd.yaml`, cambia `robot` a `scara_rrp`, `ur5e` o `kinova_gen3` para elegir el brazo. El Jacobiano se calcula al recibir cada estado articular y queda disponible en `/manipulator/jacobian`.

Para ejecutar Gazebo sin interfaz gráfica ni RViz (por ejemplo, en un servidor):

```bash
ros2 launch manipulator_mcd mcd.launch.py headless:=true
```

RViz2 usa `mcd_world` como marco fijo y muestra solo los ejes calculados por el nodo MCD. Gazebo muestra el modelo articulado en el mundo `empty`, con el plano de suelo y la mesa de trabajo. El sistema `JointStatePublisher` de Gazebo publica los joints por Gazebo Transport; el puente local traduce esos estados a `/joint_states`.

### Manipulación con el ratón

Gazebo carga el plugin `MouseDrag`. Con la simulación en marcha, usa `Ctrl` + clic derecho y arrastra un link para trasladarlo; usa `Ctrl` + clic izquierdo y arrastra para aplicar un giro. El movimiento ocurre mediante fuerzas y torques de la simulación, y los cambios articulares llegan a RViz2 a través de `/joint_states`.

La base de los manipuladores está unida al mundo mediante un joint fijo y se coloca sobre la mesa. La gravedad está activa y las articulaciones cambian al aplicar fuerzas a los links con `MouseDrag`.

La convención puede cambiarse en ejecución sin reiniciar Gazebo:

```bash
ros2 param set /mcd_frames dh_convention dh2
```

## MCI: seleccionar robot, método y objetivo

El paquete `manipulator_mci` trae un YAML estructural por robot (`mci.yaml`, `mci_ur5e.yaml` y `mci_gen3.yaml`) y dos YAML numéricos por brazo (`pinv` y `dls`). Los objetivos se expresan como `[x, y, z, roll, pitch, yaw]` respecto a `base_link`; las posiciones usan metros y la orientación radianes. El método estructural predeterminado es geométrico para SCARA, analítico para UR5e y desacoplado para Gen3. Las capturas estáticas resultantes están en `repo/Figuras/13-Trabajo_Final/MCI/`.

```bash
ros2 launch manipulator_mci mci.launch.py \
  config:="$(ros2 pkg prefix manipulator_mci)/share/manipulator_mci/config/mci_gen3.yaml" \
  headless:=true
```

Cambia el archivo de `config` para ejecutar otro brazo o comparar métodos. La opción `headless:=true` valida el salto sin GUI; omítela para abrir Gazebo y RViz2. No hay interpolación ni vídeo en este recurso.
