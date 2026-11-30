# Calculadoras dinámicas simbólicas

Hay un CSV para cada brazo: SCARA RRP, UR5e y Kinova Gen3. Cada archivo incluye las fórmulas simbólicas de Euler–Lagrange y Newton–Euler, las tablas de salida para `M(q)`, `c(q,dq)`, `g(q)` y `tau`, y las diferencias entre ambos métodos.

## Uso

1. Abre el CSV de tu robot en Excel, LibreOffice Calc o Google Sheets e importa los campos separados por punto y coma.
2. Edita las celdas de `q`, `dq`, `ddq` o gravedad en la tabla superior. Las coordenadas rotativas están en radianes y las prismáticas en metros.
3. Deja que la hoja recalcule las fórmulas. Si la aplicación pregunta si debe evaluar las fórmulas importadas, acepta para obtener las salidas.
4. Revisa los bloques de Euler–Lagrange, Newton–Euler y sus diferencias. No edites las celdas de referencias internas, que solo permiten evaluar las expresiones extensas.

La wiki explica la derivación y muestra cada elemento simbólico expandido en funciones trigonométricas; los CSV contienen la evaluación editable de dichas expresiones. El script de la wiki no es necesario para recalcular. Las masas e inercias del SCARA son estimaciones geométricas simplificadas; los otros brazos usan los parámetros presentes en sus modelos de simulación. No se incluyen fricción, fuerzas externas, Pinocchio ni control.
