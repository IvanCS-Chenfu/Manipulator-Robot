# Trabajo Final — MCI

El paquete `manipulator_mci` ofrece una misma interfaz para el objetivo cartesiano, la semilla articular, las tolerancias y la selección del robot. Calcula una configuración candidata y envía un único mensaje Gazebo `Model`; el sistema `manipulator_gz_teleport` aplica las posiciones directamente a las juntas con `Joint::ResetPosition` y deja sus velocidades a cero. No genera una trayectoria.

## Métodos disponibles en esta versión

| Robot | Geométrico/desacoplado | Numéricos |
|---|---|---|
| SCARA RRP | `geometric`: dos ramas exactas de posición 2R, articulación P y filtro de pose completa | `pinv`, `dls` |
| UR5e | `analytic`: ramas cerradas de hombro, muñeca y brazo plano; cada candidata se valida con la FK URDF local | `pinv`, `dls` |
| Kinova Gen3 | `decoupled`: centro de muñeca y orientación en dos subproblemas iterativos; semilla como criterio de redundancia | `pinv`, `dls` |

El solver analítico UR5e adapta las ecuaciones cerradas de [ROS-Industrial `ur_kin.cpp`](https://github.com/ros-industrial/universal_robot/blob/noetic-devel/ur_kinematics/src/ur_kin.cpp), bajo la licencia BSD-3-Clause del proyecto, con parámetros nominales de la cadena de referencia, no la calibración individual de un robot físico. Valida cada rama contra la FK de la URDF local antes de aceptarla. La muñeca Gen3 del modelo local se aproxima a la concurrencia nominal: la distancia máxima de sus tres ejes al centro de mínimos cuadrados es 0.175 mm. El desacoplo declara esa tolerancia y valida después la pose completa mediante FK. Si se pide tolerancia más estricta, usar `pinv` o `dls` sin desacoplar.

## Ejecución

Desde el workspace ROS 2, compilar con las versiones Gazebo indicadas por el paquete y lanzar uno de los archivos de configuración:

```bash
colcon build --merge-install --packages-up-to manipulator_mci
source install/setup.bash
ros2 launch manipulator_mci mci.launch.py config:=$(ros2 pkg prefix manipulator_mci)/share/manipulator_mci/config/mci.yaml
```

Usa `mci_ur5e.yaml` o `mci_gen3.yaml` para los otros modelos. Para repetir la comparación numérica con el mismo objetivo de cada brazo, existen `mci_scara_pinv.yaml`, `mci_scara_dls.yaml`, `mci_ur5e_pinv.yaml`, `mci_ur5e_dls.yaml`, `mci_gen3_pinv.yaml` y `mci_gen3_dls.yaml`; los YAML base seleccionan, respectivamente, `geometric`, `analytic` y `decoupled`. `target_pose` contiene `x,y,z,roll,pitch,yaw`, con radianes, respecto a `base_link`; verifica que los nombres de joint y el `tip_link` coincidan con la cadena URDF elegida. El `base_pose` solo coloca el robot en la escena; no cambia la pose objetivo relativa a `base_link`.

`mci.launch.py` inicia el mundo didáctico, el publicador MCD/Jacobiano y RViz, espera a que cargue el plugin de salto y aplica una única configuración. El mensaje produce un salto; el plugin mantiene los joints en el objetivo y las configuraciones MCI fijan la gravedad de la escena a cero para que la pose de la captura no derive. Las capturas estáticas de los tres robots están en `repo/Figuras/13-Trabajo_Final/MCI/`. Cada robot también tiene configuraciones de pseudoinversa y DLS para comparar el error y las iteraciones frente al método estructural. Este recurso no incluye vídeo ni interpolación.

## Validación de esta entrega

Los paquetes `manipulator_core`, `manipulator_mcd`, `manipulator_jacobian`, `manipulator_gz_joint_state_bridge`, `manipulator_gz_teleport` y `manipulator_mci` compilan en el workspace ROS 2 Jazzy/Gazebo Harmonic. También se contrastaron las soluciones de los algoritmos con la FK URDF expandida. La prueba integrada de salto se ejecutó para SCARA, UR5e y Gen3 en Gazebo. Se comprobó `/joint_states` en los tres casos; el cambio se aplica directamente, sin trayectoria. Las capturas estáticas de las tres posturas quedaron guardadas en el repositorio.

Para validar el cálculo y la comunicación de Gazebo sin renderizado, `mci.launch.py` ofrece `headless:=true`; para tomar las capturas finales se usa la interfaz gráfica.
