# Jacobianos de SCARA RRP, UR5e y Kinova Gen3

Los cuatro métodos se implementan por separado para cada brazo: hay doce programas independientes en las carpetas `1-diferenciacion`, `2-geometrico`, `3-propagacion-velocidades` y `4-diferencias-finitas`.

Los tres primeros usan SymPy y conservan las variables articulares simbólicas. El cuarto evalúa el MCD numéricamente en una postura `q0` y perturba un joint por vez para obtener una columna por articulación. Todos presentan el Jacobiano geométrico en el marco base, con filas `[vx, vy, vz, wx, wy, wz]` y columnas en el orden DH1 de cada brazo. La diferenciación de la cinemática directa obtiene la parte angular de `dR/dq * R.T`; la propagación aplica la matriz adjunta a las velocidades articulares locales.

## Requisitos y ejecución

- Python 3.10 o posterior.
- SymPy 1.12 o posterior.
- NumPy 1.23 o posterior (solo para diferencias finitas).

Desde `repo/Ejercicios/Python`:

```bash
python3 -m pip install -r requirements.txt
python3 4-Jacobiano/1-diferenciacion/ur5e_diferenciacion_analitica.py
python3 4-Jacobiano/2-geometrico/gen3_geometrico.py
python3 4-Jacobiano/3-propagacion-velocidades/scara_propagacion_velocidades.py
python3 4-Jacobiano/4-diferencias-finitas/ur5e_diferencias_finitas.py
```

Los demás archivos siguen el mismo patrón de robot y método. Cada programa imprime el tamaño, la convención y la matriz calculada.

## Origen de los parámetros

Las tablas DH1 y la definición de la interfaz final son las mismas que en [el subapartado 2.1 del MCD](../../../../wiki/Robots-manipuladores.md#s2-1). El SCARA didáctico tiene dos tramos de 0.250 m y un recorrido prismático positivo hacia abajo (`d3 = -s3`). Los datos del UR5e y Kinova Gen3 conservan las tablas nominales ya documentadas en ese subapartado. No se lee URDF.

## Diferencias finitas

Los programas de esta carpeta usan `t0 = 0.0 s` y `t1 = 0.1 s`. El valor inicial `q0` está definido en cada archivo. Para la columna `i`, `q1` coincide con `q0` salvo por una perturbación `DELTA_Q[i]` en el joint `i`; por tanto, la diferencia de pose entre ambos instantes permite aproximar esa columna. Las revolutas se perturban `0.001 rad` y el joint prismático del SCARA `0.001 m`. La parte angular usa el logaritmo de la rotación relativa `R1 * R0.T` en el marco base.
