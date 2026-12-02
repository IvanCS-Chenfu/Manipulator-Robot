# Contraste del modelo propio con Pinocchio

Este workspace contiene el comparador del apartado 12.1. Usa la expansión URDF de `manipulator_mcd` y evalúa cada estado con `manipulator_core` y Pinocchio. El mismo archivo URDF expandido, las mismas articulaciones, gravedad y convenciones alimentan ambos modelos.

## Requisitos

- Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, NumPy y PyYAML.
- Workspace del Trabajo Final compilado, porque aporta `manipulator_core`, `manipulator_mcd`, sus URDF y la expansión xacro.
- Pinocchio 4.1.0. El repositorio oficial distribuye bindings de Python; este workspace instala la distribución de PyPI `pin` en un entorno virtual local para no modificar el Python del sistema.

Desde la raíz `repo/Ejercicios/12-Pinocchio/Gazebo`:

```bash
bash install_pinocchio.sh
source setup_pinocchio_env.sh
```

Activa ROS 2 Jazzy y carga el workspace del Trabajo Final según su [README](../../13-Trabajo_Final/Gazebo/README.md). Después, construye este workspace desde su propia raíz:

```bash
cd repo/Ejercicios/12-Pinocchio/Gazebo
colcon build
source install/setup.bash
source setup_pinocchio_env.sh
```

El script exporta `PINOCCHIO_PYTHON_SITES`; el comparador agrega esa ruta al Python ROS y carga las bibliotecas nativas del wheel. Si Pinocchio se instaló en el Python del sistema, el comparador también puede importarlo sin esa variable.

## Comparación reproducible

Ejecuta los tres robots con los 20 estados deterministas por robot, gravedad `[0, 0, -9.81]` y semilla `20261202`:

```bash
ros2 run manipulator_pinocchio_comparison compare_models \
  --robot all --samples 20 --seed 20261202 \
  --output results/comparison.csv
```

El primer estado de cada robot es neutral. Los demás se generan con una semilla declarada, posiciones dentro de los límites URDF y rangos de velocidad/aceleración de `config/comparison.yaml`. El CSV guarda estado, magnitud, error absoluto máximo, error relativo L2, tolerancia y resultado. Una salida distinta de cero indica una o más magnitudes fuera de tolerancia.

Se comparan pose del efector respecto a `base_link`, Jacobiano geométrico, matriz de masa, vector de Coriolis/centrífugo, gravedad y esfuerzo inverso. La dinámica usa cuerpo rígido sin wrench externo. El vector viscoso `B·q_dot` se extrae de los mismos tags `<dynamics>` del URDF y se suma a ambos resultados de esfuerzo; no se atribuye a un algoritmo de Pinocchio.

Las tolerancias se fijan en el YAML antes de cada ejecución. El error relativo se informa como `n/a` cuando la norma de referencia está por debajo de la tolerancia absoluta. Coincidir valida la consistencia de las implementaciones para estos URDF y estados; no demuestra que sus parámetros representen con exactitud los robots físicos.

## Comparación del controlador articular

El controlador computed-torque de `8-Trayectorias` permite seleccionar el cálculo propio o Pinocchio con el argumento `backend:=own` o `backend:=pinocchio`. Compila primero el Trabajo Final, instala y compila este workspace, y compila después `8-Trayectorias`, como se indica en su [README](../../8-Trayectorias/Gazebo/README.md). Carga los tres overlays en ese orden y activa `setup_pinocchio_env.sh` antes de lanzar el controlador.

En dos terminales, reinicia Gazebo entre variantes y usa el mismo robot y objetivo. Para UR5e, por ejemplo:

```bash
ros2 launch manipulator_joint_trajectory trajectory.launch.py \
  robot:=ur5e headless:=true gui:=false backend:=own
```

Con la escena activa, publica una meta de 3 s en orden articular:

```bash
ros2 topic pub --once /manipulator/trajectory/joint_target std_msgs/msg/Float64MultiArray \
  "{data: [3.0, 0.3, -1.2, 1.0, -1.2, -1.4, 0.2]}"
```

Repite el lanzamiento con `backend:=pinocchio` y publica exactamente el mismo mensaje. Cada proceso crea un CSV distinto e incluye el backend, los errores, esfuerzos, saturaciones y tiempos. Para comparar esos registros:

```bash
ros2 run manipulator_pinocchio_comparison compare_control_logs \
  ../../../Figuras/12-Pinocchio/control/ur5e_own.csv \
  ../../../Figuras/12-Pinocchio/control/ur5e_pinocchio.csv \
  --output-prefix ../../../Figuras/12-Pinocchio/control/ur5e_comparacion
```

El comando genera una gráfica de error articular, norma del esfuerzo y coste temporal de RNEA, además de un CSV de resumen. Los registros de referencia y los resultados de esta prueba están en `repo/Figuras/12-Pinocchio/control/`. La medición temporal describe estas ejecuciones y este equipo; no sustituye una campaña repetida con carga y orden de ejecución controlados.
