# Trabajo Final: cinemática desde URDF

Workspace ROS 2 para seleccionar uno de los URDF incluidos, construir la cadena articular y demostrar MCD, Jacobiano y MCI en Gazebo/RViz2. El apartado `3-MCI` conserva sus métodos basados en modelos explícitos; aquí el solver DLS usa directamente la cadena del URDF.

## Contenido actual

- `src/manipulator_mcd/urdf`: descripciones y dependencias/licencias copiadas del workspace de introducción.
- `manipulator_core`: valida la cadena base-efector y comparte el grafo cinemático, el movimiento de joints y el cálculo geométrico del Jacobiano.
- `dh.py`: calcula la misma cadena con DH1 o DH2 y ofrece una evaluación directa del URDF para verificar el MCD.
- `scene.py`: convierte el URDF seleccionado a SDF, añade el publicador nativo de joints de Gazebo y abre el mundo `empty` con la mesa y el robot.
- `manipulator_gz_joint_state_bridge`: convierte el mensaje `gz.msgs.Model` de Gazebo Transport a `sensor_msgs/JointState` en `/joint_states`.
- `mcd_frames`: nodo ROS 2 que lee `sensor_msgs/JointState`, calcula los marcos y publica `visualization_msgs/MarkerArray`.
- `manipulator_jacobian`: nodo ROS 2 que calcula el Jacobiano en la configuración recibida y publica la matriz numérica `6×n` en `/manipulator/jacobian` como `std_msgs/Float64MultiArray`.
- `manipulator_ik`: nodo ROS 2 que resuelve una pose completa con DLS desde la cadena URDF, usando como semilla el estado actual, respetando límites y conservando la mejor configuración si no alcanza el objetivo.
- `manipulator_dynamics`: servicio propio que inicializa el modelo inercial del URDF y calcula numéricamente CRBA y RNEA para el estado que el cliente solicita.
- `manipulator_dynamics_interfaces`: define el servicio `ComputeDynamics`, que recibe nombres y valores de joints y devuelve `M`, `c`, `g` y `tau`.
- `manipulator_gz_teleport`: plugin Gazebo para aplicar la solución articular como un salto instantáneo y mantenerla fija durante la captura.
- `mcd.launch.py`: abre Gazebo e inicia el puente de estados, los nodos MCD y Jacobiano y RViz2.
- `ik.launch.py`: abre la misma escena, ejecuta MCD, Jacobiano y MCI y verifica el resultado leído de Gazebo.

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
colcon build
source install/setup.bash
ros2 launch manipulator_mcd mcd.launch.py
```

El launch MCD inicia Gazebo, el puente que convierte el estado articular de Gazebo a `/joint_states`, el nodo MCD, el nodo Jacobiano y RViz2. En `src/manipulator_mcd/config/mcd.yaml`, cambia `robot` a `scara_rrp`, `ur5e` o `kinova_gen3` para elegir el brazo. El Jacobiano se calcula al recibir cada estado articular y queda disponible en `/manipulator/jacobian`.

### MCI genérico desde URDF

Configura `robot` y `target_pose` en `src/manipulator_ik/config/ik.yaml`. La pose se expresa respecto a `base_link` como `[x, y, z, roll, pitch, yaw]`, con posición en metros y orientación en radianes. Ejecuta:

```bash
ros2 launch manipulator_ik ik.launch.py
```

El nodo espera el estado completo en `/joint_states`, resuelve desde esa configuración, imprime la solución y el residuo, y envía los joints al plugin para teletransportarlos. El Jacobiano geométrico y la FK se recalculan desde el URDF en cada iteración; no se emplean tablas DH particulares ni una solución precalculada. `ALCANZADA` significa que posición y orientación quedan dentro de sus tolerancias. Si no, el nodo envía la mejor aproximación hallada y reporta `NO ALCANZADA` con el error medido en Gazebo. Un residuo no prueba por sí solo que la causa sea la geometría: también pueden intervenir límites articulares, singularidades o convergencia local.

`orientation_scale` (m/rad) controla la importancia relativa del error angular frente al lineal al elegir la mejor aproximación. En SCARA, el solver conserva los seis componentes del objetivo, pero la orientación no realizable queda como residuo y se declara el objetivo no alcanzado.

Para ejecutar Gazebo sin interfaz gráfica ni RViz (por ejemplo, en un servidor):

```bash
ros2 launch manipulator_mcd mcd.launch.py headless:=true
```

RViz2 usa `mcd_world` como marco fijo y muestra solo los ejes calculados por el nodo MCD. Gazebo muestra el modelo articulado en el mundo `empty`, con el plano de suelo y la mesa de trabajo. El sistema `JointStatePublisher` de Gazebo publica los joints por Gazebo Transport; el puente local traduce esos estados a `/joint_states`.

### Cálculo dinámico desde URDF

Este nodo no inicia Gazebo, no lee `/joint_states` ni ordena movimiento. Al arrancar expande el URDF/Xacro seleccionado en `src/manipulator_dynamics/config/dynamics.yaml` y carga una vez masas, centros de masa, tensores de inercia, geometría y cadena articular. En cada solicitud evalúa CRBA y RNEA para los valores hipotéticos o medidos que envía el cliente. La gravedad del YAML está expresada en `base_link`; se puede usar esa gravedad configurada o indicar otra en la solicitud.

Compila el workspace y arranca solo el servicio:

```bash
source "/ruta/a/ROS2Jazzy/ros2-linux/ros2-linux/setup.bash"
export COLCON_PYTHON_EXECUTABLE=/usr/bin/python3
cd repo/Ejercicios/13-Trabajo_Final/Gazebo
colcon build
source install/setup.bash
ros2 launch manipulator_dynamics dynamics.launch.py
```

Para cambiar de brazo, edita `robot` en `src/manipulator_dynamics/config/dynamics.yaml` (`scara_rrp`, `ur5e` o `kinova_gen3`) y vuelve a lanzar. El servicio conserva el mismo orden de joints definido por la cadena base-efector; envía los nombres junto a los valores en radianes, m/s de coordenadas articulares o sus derivadas correspondientes (los joints prismáticos usan metros). Ejemplo UR5e en reposo, con gravedad configurada:

```bash
ros2 service call /manipulator/compute_dynamics manipulator_dynamics_interfaces/srv/ComputeDynamics \
  "{joint_names: [shoulder_pan_joint, shoulder_lift_joint, elbow_joint, wrist_1_joint, wrist_2_joint, wrist_3_joint], position: [0.0, -1.57, 1.57, -1.57, -1.57, 0.0], velocity: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], acceleration: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], use_configured_gravity: true, gravity: [0.0, 0.0, 0.0]}"
```

La respuesta contiene `mass_matrix` como matriz `n×n` aplanada por filas (reconstruible con el orden de `joint_names`), y `coriolis`, `gravity` y `torque` como vectores de longitud `n`. `coriolis` agrupa los términos dependientes de velocidad, `gravity` los gravitatorios y `torque` es el resultado de RNEA para las posiciones, velocidades, aceleraciones y gravedad recibidas; verifica la relación `tau = M·q_ddot + c + g`. `position` usa radianes en joints de rotación y metros en joints prismáticos; `velocity` usa rad/s o m/s, y `acceleration` rad/s² o m/s². Este servicio solo evalúa magnitudes: no controla el robot. El modelo admite joints móviles únicamente en la cadena seleccionada y conserva las ramas fijas, como la herramienta; informa un error si encuentra una rama móvil que no pertenece a ella.

### Manipulación con el ratón

Gazebo carga el plugin `MouseDrag`. Con la simulación en marcha, usa `Ctrl` + clic derecho y arrastra un link para trasladarlo; usa `Ctrl` + clic izquierdo y arrastra para aplicar un giro. El movimiento ocurre mediante fuerzas y torques de la simulación, y los cambios articulares llegan a RViz2 a través de `/joint_states`.

La base de los manipuladores está unida al mundo mediante un joint fijo y se coloca sobre la mesa. La gravedad está activa y las articulaciones cambian al aplicar fuerzas a los links con `MouseDrag`.

La convención puede cambiarse en ejecución sin reiniciar Gazebo:

```bash
ros2 param set /mcd_frames dh_convention dh2
```
