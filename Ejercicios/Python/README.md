# Diagramas del MCD con DH

Este ejemplo genera diagramas 3D de los marcos asignados con las convenciones DH clásica (DH1) y modificada (DH2), para tres robots. En DH1 produce una vista de referencia y dos configuraciones acumulativas por robot: `J2 +45°`, y ese cambio más `J3 +45°` (o `s3 +0.050 m` para el SCARA). En DH2 genera la vista de referencia. En el repositorio de GitHub, las figuras se exportan como PNG a `Figuras/2-MCD` y `Figuras/2-MCD/comprobacion` (en este workspace, bajo `repo/Figuras/2-MCD`). Los croquis isométricos que combinan geometría y joints son SVG vectoriales preparados por separado, sin generarlos con Python. Las dos figuras generales de parámetros DH también están en esa carpeta, descargadas de Wikimedia Commons con sus atribuciones y licencias; tampoco las genera este programa.

## Requisitos y ejecución

- Python 3.10 o posterior.
- NumPy 1.23 o posterior.
- Matplotlib 3.6 o posterior.
- SymPy 1.12 o posterior para los cálculos simbólicos de Jacobianos.

Desde la carpeta `repo/Ejercicios/Python`:

```bash
python3 -m pip install -r requirements.txt
python3 mcd_frames.py
```

El comando predeterminado genera las tres vistas de referencia DH1, las seis configuraciones de comprobación DH1 y una vista de referencia DH2 por robot. Para elegir un robot o un método:

```bash
python3 mcd_frames.py --robot ur5e --metodo dh1
python3 mcd_frames.py --robot gen3 --metodo dh2
```

Robots disponibles: `scara`, `ur5e` y `gen3`. Métodos: `dh1` y `dh2`. Las vistas de referencia conservan los nombres `<robot>_<metodo>_marcos.png`; las configuraciones de comprobación DH1 se guardan en `comprobacion/` con sufijos `_j2` y `_j2_j3`.

## Datos y límites del esquema

El programa contiene parámetros nominales explícitos y no abre ni interpreta archivos URDF. Los datos del UR5e proceden de la tabla cinemática publicada por Universal Robots; los del Gen3, de la tabla de DH clásica para la muñeca esférica de 7 DoF de su guía de usuario. El SCARA RRP es el modelo didáctico definido en este proyecto, con dos eslabones de 250 mm. La vista DH2 se genera con las transformaciones modificadas de Craig a partir de los parámetros del mismo modelo; conserva la pose del efector, aunque cambien los marcos intermedios.

Las vistas son esquemas de ejes y longitudes cinemáticas. No representan la carcasa, las dimensiones exteriores ni la calibración particular de una unidad física. En el SCARA, el recorrido prismático positivo baja, por lo que la coordenada DH se define como `d3 = -s3`.

## Jacobianos del apartado 4

En [`4-Jacobiano`](4-Jacobiano/README.md) se incluyen doce programas independientes: diferenciación de la cinemática directa, método geométrico, propagación de velocidades y diferencias finitas, para SCARA RRP, UR5e y Kinova Gen3. Los tres primeros mantienen las variables articulares simbólicas; diferencias finitas usa configuraciones de referencia y perturba un joint por vez para imprimir todas las columnas de la matriz.

Los programas usan las mismas tablas DH1 de esta wiki y expresan el Jacobiano geométrico en la base, con filas `[vx, vy, vz, wx, wy, wz]`. El código y la explicación se describen en [4.1, construcción del Jacobiano](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki/Cinematica-y-restricciones#s4-1) y [4.2, diferencias finitas](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki/Cinematica-y-restricciones#s4-2).

Fuentes de parámetros:

- Universal Robots, [DH Parameters for calculations of kinematics and dynamics](https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/).
- Kinova, [Gen3 Ultra lightweight robot User Guide](https://www.kinovarobotics.com/uploads/User-Guide-Gen3-R07.pdf), tabla 94 y figuras 84/88.
- SCARA RRP didáctico: geometría nominal de dos eslabones de 250 mm definida para esta wiki.
