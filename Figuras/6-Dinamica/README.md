# Cálculo dinámico de los manipuladores

En cada CSV se editan los valores de `q`, `dq`, `ddq` y gravedad. Después se ejecuta:

```bash
python3 calcular_dinamica.py
```

El script actualiza `M(q)`, `c(q,dq)`, `g(q)`, los pares por Euler–Lagrange y Newton–Euler, y las comprobaciones numéricas de cada robot. Requiere Python 3 y NumPy; expande los Xacro con la implementación vendorizada en el proyecto. El SCARA RRP usa inercias estimadas. Las coordenadas prismáticas se expresan en metros y las rotativas en radianes.
