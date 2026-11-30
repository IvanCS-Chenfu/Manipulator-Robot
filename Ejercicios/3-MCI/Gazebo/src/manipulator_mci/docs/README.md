# Apartado 3 — Modelo Cinemático Inverso

El paquete `manipulator_mci` ofrece una misma interfaz para el objetivo cartesiano, la semilla articular, las tolerancias y la selección del robot. Calcula una configuración candidata y envía un único mensaje Gazebo `Model`; el sistema `manipulator_gz_teleport` aplica las posiciones directamente a las juntas con `Joint::ResetPosition` y deja sus velocidades a cero. No genera una trayectoria.

## Métodos disponibles en esta versión

| Robot | Geométrico/desacoplado | Numéricos |
|---|---|---|
| SCARA RRP | `geometric`: dos ramas exactas de posición 2R, articulación P y filtro de pose completa | `pinv`, `dls` |
| UR5e | `analytic`: ramas cerradas de hombro, muñeca y brazo plano; cada candidata se valida con la FK DH1 completa | `pinv`, `dls` |
| Kinova Gen3 | `decoupled`: centro de muñeca y orientación en dos subproblemas iterativos; semilla como criterio de redundancia | `pinv`, `dls` |

El solver analítico UR5e adapta las ecuaciones cerradas de [ROS-Industrial `ur_kin.cpp`](https://github.com/ros-industrial/universal_robot/blob/noetic-devel/ur_kinematics/src/ur_kin.cpp), bajo la licencia BSD-3-Clause del proyecto, con parámetros nominales y transformaciones DH1 fijadas en este paquete. No lee el URDF; esa derivación automática se reserva al Trabajo Final. Valida cada rama contra la FK DH1 completa antes de aceptarla. Para Gen3, la muñeca es esférica en el modelo nominal, con una discrepancia local de 0.175 mm entre los ejes: el desacoplo declara una tolerancia explícita y valida luego la pose completa mediante FK DH1. Si se pide una tolerancia más estricta, se puede usar `pinv` o `dls` sin desacoplar.

## Ejecución

Desde el workspace ROS 2, compilar con las versiones Gazebo indicadas por el paquete y lanzar uno de los archivos de configuración:

```bash
colcon build --merge-install --packages-up-to manipulator_mci
source install/setup.bash
ros2 launch manipulator_mci mci.launch.py config:=$(ros2 pkg prefix manipulator_mci)/share/manipulator_mci/config/mci.yaml
```

Usa `mci_ur5e.yaml` o `mci_gen3.yaml` para los otros modelos. Para repetir la comparación numérica con el mismo objetivo de cada brazo, existen `mci_scara_pinv.yaml`, `mci_scara_dls.yaml`, `mci_ur5e_pinv.yaml`, `mci_ur5e_dls.yaml`, `mci_gen3_pinv.yaml` y `mci_gen3_dls.yaml`; los YAML base seleccionan, respectivamente, `geometric`, `analytic` y `decoupled`. `target_pose` contiene `x,y,z,roll,pitch,yaw`, con radianes, respecto a `base_link`; cada modelo DH1 usa el orden articular fijo definido en el paquete. El `base_pose` solo coloca el robot en la escena; no cambia la pose objetivo relativa a `base_link`.

`mci.launch.py` inicia el mundo didáctico, el puente de estados articulares, el plugin de salto y el nodo MCI. No lanza el nodo MCD/Jacobiano ni RViz. El plugin aplica un salto y mantiene las juntas en el objetivo; los YAML MCI ponen la gravedad a cero para conservar la pose durante la captura. Las capturas estáticas de los tres robots están en `Figuras/3-MCI/`. Cada robot tiene configuraciones de pseudoinversa y DLS para comparar el error y las iteraciones frente al método estructural. Este recurso no incluye vídeo ni interpolación.

## Hojas de cálculo CSV

Los CSV de `Figuras/3-MCI/` separan dos tipos de material. Los métodos geométrico SCARA, analítico UR5e y el centro de muñeca del Gen3 tienen fórmulas de hoja de cálculo que recalculan al editar la pose. Hay además seis hojas iterativas, una para cada combinación de robot y `pinv`/`dls`: cada una despliega ocho actualizaciones de FK, error de pose, Jacobiano, incremento articular y nueva configuración. La pseudoinversa se escribe con ecuaciones normales (y en forma de espacio de tarea para Gen3); requiere rango completo, por eso las semillas de los YAML `*_pinv.yaml` evitan singularidades exactas. Cerca de una singularidad las ecuaciones normales pueden estar mal condicionadas. DLS añade `λ²I` a la matriz que se invierte y amortigua ese efecto.

`mci-gen3-desacoplado-iterativo.csv` recalcula diez pasos para colocar el centro y diez pasos para orientar la muñeca al editar la pose. `mci-gen3-desacoplado-iteraciones.csv` conserva el registro numérico completo de una ejecución, incluida la búsqueda lineal que omite la calculadora. Usa la pose/tolerancias de `mci_gen3.yaml` y una semilla distinta tomada de `mci_gen3_dls.yaml`, porque la semilla de captura del desacoplo ya estaba en el objetivo y no producía actualizaciones visibles. Para regenerar los CSV desde los YAML, ejecuta el script desde `repo/Ejercicios/3-MCI/`:

```bash
python3 tools/generar_csv.py
```

Las hojas iterativas son demostraciones pedagógicas sin límites articulares ni búsqueda lineal; el nodo ROS 2 aplica ambos y verifica la pose desde `/joint_states`.

## Validación de esta entrega

El workspace propio del apartado contiene `manipulator_mci`, `manipulator_gz_teleport`, `manipulator_gz_joint_state_bridge` y `manipulator_gz_scene`. El nodo usa los modelos DH1 explícitos del paquete, calcula la solución y la envía al plugin de salto. Después compara la pose DH1 calculada con el objetivo a partir de los joints recibidos en `/joint_states`; no procesa el URDF. La extracción automática desde URDF queda reservada al Trabajo Final.

El workspace se compiló con ROS 2 Jazzy y Gazebo Harmonic. Las nueve combinaciones de método y robot se ejecutaron con `headless:=true`; en cada caso el nodo publicó el salto y confirmó el error de pose desde `/joint_states` dentro de las tolerancias del YAML. Para tomar las capturas se omite `headless:=true` y se usa la interfaz gráfica.
