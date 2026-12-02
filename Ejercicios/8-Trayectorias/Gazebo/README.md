# Seguimiento articular por torque en Gazebo

Este workspace contiene los paquetes ROS 2 de los subapartados 8.1 y 8.2. Ambos abren Gazebo con su GUI Tkinter y permiten seleccionar SCARA RRP, UR5e o Kinova Gen3. El primero sigue destinos articulares; el segundo interpola una pose cartesiana, resuelve el MCI y reutiliza el controlador por torque de 8.1.

## Dependencias

El paquete reutiliza componentes de los ejercicios anteriores:

- `manipulator_core`, con el modelo dinámico URDF y la ruta optimizada `RigidBodyDynamics.inverse_dynamics`.
- `manipulator_mcd`, para expandir el URDF y preparar la escena de Gazebo.
- Los puentes `manipulator_gz_joint_state_bridge` y `manipulator_gz_gravity` del Trabajo Final.
- ROS 2 Jazzy, Gazebo Harmonic, Tkinter, NumPy, PyYAML y Matplotlib.

Compila este workspace después de compilar y cargar los workspaces de los que depende:

```bash
source /ruta/a/ros2-jazzy/setup.bash
source /ruta/a/gazebo-harmonic/setup.bash
source /ruta/al/Trabajo-Final/Gazebo/install/setup.bash
cd /ruta/a/8-Trayectorias/Gazebo
colcon build --merge-install
source install/setup.bash
```

En el repositorio de este proyecto, el workspace del Trabajo Final está en `../13-Trabajo_Final/Gazebo`. Las rutas de setup deben sustituirse por las rutas de instalación disponibles en el equipo.

Para comparar el mismo controlador con Pinocchio, instala la dependencia y compila también el workspace del apartado 12. Carga ambos overlays antes de este workspace; el script exporta la ruta del wheel Python de Pinocchio:

```bash
# Ejecuta esta secuencia desde la raíz de 8-Trayectorias/Gazebo.
cd ../../13-Trabajo_Final/Gazebo
colcon build
source install/setup.bash
cd ../../12-Pinocchio/Gazebo
bash install_pinocchio.sh
colcon build
source install/setup.bash
source setup_pinocchio_env.sh
cd ../../8-Trayectorias/Gazebo
colcon build --merge-install
source install/setup.bash
```

## Ejecución

```bash
ros2 launch manipulator_joint_trajectory trajectory.launch.py robot:=ur5e
```

El backend predeterminado es el propio (`dynamics_backend: own`). Para usar Pinocchio con la misma ley computed-torque, ganancias, escena y consigna, inicia la misma aplicación con `backend:=pinocchio`. También se puede elegir en `trajectory.yaml`; el argumento de launch tiene prioridad. El backend se guarda en cada fila del CSV y en su nombre de archivo (`own` o `pinocchio`). Para una comparación controlada, reinicia la escena entre variantes y publica el mismo destino `[duración, q_f...]` en `/manipulator/trajectory/joint_target` una vez que haya estado articular:

```bash
ros2 topic pub --once /manipulator/trajectory/joint_target std_msgs/msg/Float64MultiArray \
  "{data: [3.0, 0.3, -1.2, 1.0, -1.2, -1.4, 0.2]}"
```

Ese ejemplo es para UR5e y usa el orden de joints de `trajectory.yaml`; la primera componente es la duración en segundos y las seis restantes son posiciones objetivo en radianes. Para SCARA o Gen3 publica un valor de duración más un destino por cada joint. Compara los CSV de ambas ejecuciones, incluidos error articular, torque aplicado, saturaciones y tiempos de dinámica. La serie de tiempos depende también de carga del sistema, versión de Python y compilación, así que debe interpretarse junto a seguimiento y comandos.

El argumento `robot` admite `scara_rrp`, `ur5e` y `kinova_gen3`. `headless:=true` oculta la ventana de Gazebo y `gui:=false` oculta la GUI de control; ambos valores son útiles para una ejecución automatizada. La configuración de escena, postura inicial, ganancias, signos de esfuerzo y tópicos está en `src/manipulator_joint_trajectory/config/trajectory.yaml`.

La GUI presenta un slider de destino por joint y uno para la duración. Los joints rotativos se muestran en grados y el prismático en metros; los mensajes ROS usan radianes y metros. Los límites de los sliders y los esfuerzos máximos se obtienen del URDF. **Ejecutar trayectoria** toma la postura y velocidad medidas en ese instante como condiciones iniciales; **Detener y sostener** cancela la referencia y conserva la postura articular medida.

Para seguimiento cartesiano:

```bash
ros2 launch manipulator_cartesian_trajectory cartesian.launch.py robot:=ur5e
```

La GUI recibe xyz en metros y roll/pitch/yaw en grados, además de la duración y **N**, el número entero de puntos cartesianos incluyendo los extremos. La ruta interpola posición y orientación; el MCI DLS se resuelve en cada uno de esos N puntos, con la solución anterior como semilla. Una interpolación quíntica de Hermite entre las soluciones articulares produce referencias a la frecuencia del controlador. Antes de mover el brazo, el planificador comprueba convergencia del MCI, límites, continuidad, singularidades y desviación entre la ruta cartesiana y su interpolación articular. Si alguna verificación falla, rechaza la trayectoria y recomienda cambiar la meta o aumentar N. Los tópicos de la instancia cartesiana se aíslan bajo `/manipulator/cartesian_trajectory/<robot>/` para no mezclar señales con 8.1.

## Generación, seguimiento y tópicos

El generador toma el objetivo de `/manipulator/trajectory/joint_target`, un `Float64MultiArray` con `[duración, q_f, ...]`, en el orden de joints del robot. Construye una referencia polinómica cúbica por joint desde $(q_0,\dot q_0)$ medidos hasta $(q_f,0)$. Publica posición, velocidad y aceleración deseadas a 200 Hz en `/manipulator/trajectory/reference`.

El controlador lee `/joint_states` y calcula a 200 Hz nominales (configurable mediante `control_period` en segundos)

$$
\ddot q_{cmd}=\ddot q_d+K_p(q_d-q)+K_d(\dot q_d-\dot q),\qquad
\tau_{modelo}=\operatorname{RNEA}(q,\dot q,\ddot q_{cmd},g)+B\dot q.
$$

La dinámica inversa usa `RigidBodyDynamics.inverse_dynamics`, que devuelve exactamente el mismo torque que `compute(...).torque` sin construir la matriz de masa y los términos que este lazo no necesita. Antes de publicar el esfuerzo se aplica el signo de convención configurado para Gazebo y se satura con el límite declarado en el URDF. Si el estado articular deja de actualizarse, el controlador deja de enviar esfuerzos. El tópico `/manipulator/trajectory/stop` permite cancelar el movimiento y pasar a sostén.

## Registro y gráficas

Cada ejecución crea CSV en `/tmp/manipulator_robot/`. El registro articular incluye referencias, medidas, errores, aceleración ordenada, esfuerzo calculado/aplicado, margen, saturación, modo y tiempos de estado, referencia y controlador. El registro cartesiano incluye la pose deseada, la pose medida por MCD, errores cartesianos, número/índice de punto, singularidad y desviación de la interpolación articular. `inverse_dynamics_ms` mide el tiempo de pared de RNEA; `inverse_dynamics_cpu_ms` mide el tiempo de CPU empleado por el proceso. Tras completar o detener la trayectoria, el controlador registra también dos segundos de sostén.

```bash
ros2 run manipulator_joint_trajectory plot_log /tmp/manipulator_robot/joint_trajectory_ur5e_<fecha>.csv \
  --output-prefix /ruta/al/repositorio/repo/Figuras/8-Trayectorias/ur5e_seguimiento
```

El comando genera las gráficas `_posicion.png` y `_error_esfuerzo.png`. Se deben comparar las curvas medidas con la referencia durante todo el movimiento; la posición final por sí sola no muestra errores transitorios ni saturación.

En el paquete cartesiano, pasa ambos CSV (planificador cartesiano y controlador) al generador:

```bash
ros2 run manipulator_cartesian_trajectory plot_cartesian_log \
  /tmp/manipulator_robot/cartesian_trajectory_ur5e_<fecha>.csv \
  /tmp/manipulator_robot/cartesian_joint_control_ur5e_<fecha>.csv \
  --robot ur5e --output-prefix /ruta/al/repositorio/repo/Figuras/8-Trayectorias/ur5e_cartesiana
```

Se generan cuatro figuras: pose cartesiana deseada/medida/MCD de la referencia, errores cartesianos y desviación del camino, seguimiento articular por joint y esfuerzos aplicados. La diferencia entre pose deseada y medida evalúa el seguimiento; la diferencia entre la pose deseada y el MCD de la referencia muestra el error introducido al interpolar entre los N puntos de MCI.

## Evidencia de validación local

Se enviaron objetivos de prueba de 2 s a cada modelo en Gazebo headless. Las tres pruebas terminaron sin saturación de esfuerzo. SCARA RRP y UR5e alcanzaron los objetivos con error final inferior a $10^{-4}$ rad/m en los joints medidos; Gen3 quedó por debajo de $1.4\times10^{-2}$ rad en el joint con mayor error final. Durante las pruebas se encontró y corrigió un signo empírico heredado de la demostración de gravedad: el esfuerzo de `joint3` del SCARA debe enviarse con signo positivo en este puente para avanzar hacia el objetivo prismático. La configuración matemática de la dinámica no se invirtió.

Estas pruebas verifican el flujo del generador, el controlador y el puente con el simulador existente; no constituyen una validación física del modelo inercial. Una desviación repetible debe investigarse comparando el modelo, la convención del actuador, la saturación y el estado medido.
