# Robot de 6 GDL con muñeca esférica

[![SolidWorks 2026](https://img.shields.io/badge/SolidWorks-2026-DA291C)](https://www.solidworks.com/)
[![MATLAB R2025b](https://img.shields.io/badge/MATLAB-R2025b-0076A8)](https://www.mathworks.com/products/matlab.html)
[![Simulink / Simscape](https://img.shields.io/badge/Simulink-Simscape%20Multibody-0076A8)](https://www.mathworks.com/products/simscape-multibody.html)
[![Licencia: CC BY 4.0](https://img.shields.io/badge/Licencia-CC%20BY%204.0-lightgrey)](LICENSE)

Brazo robótico de 6 grados de libertad diseñado por Nantai Nava Nolazco: tres juntas RRR para posicionar el centro de la muñeca y una muñeca esférica para la orientación. Está diseñado en SolidWorks 2026 y simulado en MATLAB/Simulink (Simscape Multibody), con control por joystick y un modelo cinemático completo (directa, inversa y Jacobiano).

<p align="center">
  <img src="Robot_6GDL_V13/04_Documentacion/Reporte_Cinematica_LaTeX/render.png" alt="Robot 6 GDL V13 en Home (SolidWorks)" height="420">
  &nbsp;&nbsp;
  <img src="Robot_6GDL_V13/04_Documentacion/Reporte_Cinematica_LaTeX/configs.png" alt="Configuraciones del robot" height="420">
</p>

<p align="center"><em>Versión actual V13: render en Home (izquierda) y configuraciones de prueba (derecha).</em></p>

## Clonar solo la versión V13

Este repositorio trae todas las versiones (V04 a V13). Si solo quieres la versión final, puedes descargar únicamente la carpeta `Robot_6GDL_V13` y el paquete de ROS 2 con *sparse checkout*. La descarga es mucho menor (tamaños aproximados):

| Qué descargas | Tamaño aprox. |
|---|---|
| Repositorio completo (todas las versiones) | ≈ 139 MiB |
| Solo `Robot_6GDL_V13` + `ros2` | ≈ 32 MiB |
| Solo `ros2` | ≈ 5 MiB |

```bash
git clone --filter=blob:none --no-checkout https://github.com/Ulimanopano/Robot-6GDL.git
cd Robot-6GDL
git sparse-checkout set --cone Robot_6GDL_V13 ros2
git checkout main
```

Si solo quieres el paquete de ROS 2:

```bash
git clone --filter=blob:none --no-checkout https://github.com/Ulimanopano/Robot-6GDL.git
cd Robot-6GDL
git sparse-checkout set --cone ros2
git checkout main
```

Los archivos de la raíz (`README.md`, `LICENSE`, etc.) se descargan siempre. Con `--filter=blob:none` los archivos se bajan al hacer `git checkout`, y solo los de las carpetas elegidas. Para añadir otra versión después: `git sparse-checkout add Robot_6GDL_V11`. El repositorio no usa Git LFS, así que no hace falta instalar nada más.

## Características

- **6 GDL**: brazo RRR (base, hombro y codo) más una muñeca esférica (J4, J5 y J6 se cruzan en un punto).
- **Estructura**: placas de aluminio 6061 de 1/4" (6.35 mm), aligeradas con ventanas tipo armadura.
- **Actuadores**: motores sin escobillas Steadywin con reductor planetario.
- **Control con joystick en Simulink**: modelo rápido con un visor 3D propio, sin Mechanics Explorer, y dos modos (posición y orientación).
- **Modelo cinemático completo**: D-H modificado (Craig), cinemática directa, inversa por desacoplo (8 soluciones), Jacobiano geométrico y singularidades. Está validado contra el ensamble de SolidWorks.
- **Análisis de par** de las juntas y generador de trayectoria quíntica (desde V11).

### Motores

| Junta | Motor | Driver |
|---|---|---|
| J1, J4, J5, J6 | GIM3505-36 | GDZ3 |
| J2 | GIM6010-48 | GDZ468H |
| J3 | GIM3510-64 | GDZ34H |

## Cinemática

Los marcos se asignan con la **convención D-H modificada (Craig)**: $T_{i-1,i} = R_x(\alpha_{i-1})\,T_x(a_{i-1})\,R_z(\theta_i)\,T_z(d_i)$.

| i | α<sub>i−1</sub> | a<sub>i−1</sub> (mm) | d<sub>i</sub> (mm) | θ<sub>i</sub> |
|:-:|:-:|:-:|:-:|:-:|
| 1 | 0° | 0 | 224 | θ<sub>1</sub> |
| 2 | +90° | 0 | 0 | θ<sub>2</sub> + 90° |
| 3 | 0° | 160 | 0 | θ<sub>3</sub> − 90° |
| 4 | −90° | 0 | 160 | θ<sub>4</sub> |
| 5 | +90° | 0 | 0 | θ<sub>5</sub> |
| 6 | −90° | 0 | 0 | θ<sub>6</sub> |
| 7 (herramienta) | 0° | 0 | 83.35 | 0 (fijo) |

- Con todas las juntas en 0° (**Home**), el brazo queda vertical y la brida de la herramienta está a **627.35 mm** de la base (224 + 160 + 160 + 83.35).
- Los offsets de +90° en θ<sub>2</sub> y −90° en θ<sub>3</sub> hacen que la configuración cero coincida con el Home del ensamble de SolidWorks.

<p align="center">
  <img src="Robot_6GDL_V13/04_Documentacion/Reporte_Cinematica_LaTeX/frames.png" alt="Asignación de marcos D-H en Home" height="380">
  &nbsp;&nbsp;
  <img src="Robot_6GDL_V13/04_Documentacion/Reporte_Cinematica_LaTeX/fig_ik.png" alt="Geometría de la cinemática inversa" height="380">
</p>

<p align="center"><em>Asignación de marcos en Home (izquierda) y triángulo hombro-codo-muñeca de la cinemática inversa (derecha).</em></p>

📄 El reporte completo (matrices de transformación, cinemática directa e inversa, ejemplo numérico, Jacobiano y singularidades) está en
[`Kinematics_Robot6DOF_V13.pdf`](Robot_6GDL_V13/04_Documentacion/Reporte_Cinematica_LaTeX/Kinematics_Robot6DOF_V13.pdf).

## Versiones

Las versiones 1 a 3 no existen como carpeta: esos cambios se hicieron directamente sobre la v4.

| Carpeta | Qué tiene |
|---|---|
| `Robot_6GDL_V04` | Primer diseño completo: juntas tipo horquilla con chumaceras KFL y pernos de hombro. |
| `Robot_6GDL_V05` | Cambios del compañero: baleros 696ZZ y "ejefalso" en lugar de las chumaceras. |
| `Robot_6GDL_V06` | Igual que V05, con el robot de pie. |
| `Robot_6GDL_V07` | Ensamble por eslabones (base_link … link_6) y tabla D-H validada contra el CAD. |
| `Robot_6GDL_V08` | Brazo simétrico: tornillería completa, caja de electrónica (Raspberry Pi 5), STEP por eslabón y modelo en Simscape. |
| `Robot_6GDL_V09` | Relaciones de posición con el origen de cada eslabón en su marco D-H, correcciones del profesor (placas de 1/4") y Simulink siguiendo la tabla D-H. |
| `Robot_6GDL_V10` | V9 con los orígenes de los eslabones según el dibujo de la compañera; sirvió para mostrar por qué esa tabla D-H no describe el robot. Los archivos internos conservan el nombre V9_2. |
| `Robot_6GDL_V11` | Masas de motores corregidas, análisis de par de las juntas, base nueva y generador de trayectoria quíntica en Simulink. |
| `Robot_6GDL_V12` | En diseño; todavía no se publica. |
| [`Robot_6GDL_V13`](Robot_6GDL_V13/) | **Versión actual.** V11 aligerada: ventanas tipo armadura en 10 placas de 1/4", control con joystick en Simulink (modelo rápido con visor propio) y reporte de cinemática (D-H modificado, directa, inversa y Jacobiano) en LaTeX. |

## Estructura de cada versión (desde V7)

```
Robot_6GDL_Vxx/
├── Robot_6GDL_Vxx.SLDASM   ensamble principal
├── 01_Links/               subensambles de cada eslabón (base_link … link_6)
├── 02_Piezas/              piezas propias, motores, baleros, tornillería y electrónica
├── 03_STEP/                exportaciones STEP
├── 04_Documentacion/       apuntes, listas, gráficas de par y (en V13) el reporte de cinemática en LaTeX
├── 05_Matlab/              modelos de Simulink, Live Script y STEP por eslabón (en V13 también STL ligeros)
└── 06_VSCode/              script de Python con la tabla D-H modificada (desde V11)
```

## Cómo usarlo

1. Descarga o clona el repositorio:
   ```bash
   git clone https://github.com/Ulimanopano/Robot-6GDL.git
   ```
2. **CAD:** abre `Robot_6GDL_V13/Robot_6GDL_V13.SLDASM` (o el `.SLDASM` de la versión que quieras) en SolidWorks 2026 o más nuevo.
3. **Simulación con joystick (MATLAB R2025b):**
   - En MATLAB, cambia la carpeta actual a `Robot_6GDL_V13/05_Matlab`. Los modelos buscan los STEP y STL por nombre en esa misma carpeta.
   - Abre y ejecuta `Robot_V13_CI_Joystick_rapido.slx`. Se abre el visor 3D `visor_robot_v13.m`, que muestra la pose, la matriz T<sub>7</sub><sup>0</sup>, los ángulos, la posición de la punta y los pares.
   - Controles: con la **palanca izquierda y derecha** mueves el robot, y el **botón A** cambia entre el modo *posición* y el modo *orientación*.
   - Si no hay control conectado, el robot se queda quieto.
4. **Otros modelos:** `Robot_V13_DH.slx` (Simscape siguiendo la tabla D-H), `Robot_V13_DH_Torque.slx` y `Robot_V13_DH_Dinamica.slx` (par y dinámica), y `Cinematica_directa_V13.mlx` (Live Script).
5. **Reporte:** el `.tex` de `04_Documentacion/Reporte_Cinematica_LaTeX/` se compila con `pdflatex` (dos pasadas) o subiendo la carpeta a Overleaf.

## ROS 2 Jazzy

El paquete [`ros2/proyecto6gdl`](ros2/) lleva el V13 a ROS 2: descripción URDF/xacro a partir de la tabla D-H modificada y las mallas del V13. Probado en Ubuntu 24.04 con ROS 2 Jazzy y MoveIt 2.12.4, **solo en simulación**.

| Función | Estado |
|---|---|
| Visualización en RViz2 con control de las 6 articulaciones | ✅ funciona |
| Planeación y ejecución con MoveIt 2 + ros2_control (mock hardware) | ✅ funciona, solo simulación |
| Cinemática del URDF contra el modelo analítico | ✅ verificada en 500 poses aleatorias (error máximo 5.6e-16) |
| Simulación en Gazebo Harmonic | 🕓 planeada |
| Control del robot real (hardware interface) | 🚧 en progreso |

| Visualización en RViz2 | MoveIt 2 + ros2_control (mock hardware) |
|:---:|:---:|
| ![Las 6 articulaciones en RViz2](ros2/images/rviz_joints.gif) | ![Planeación y ejecución con MoveIt 2](ros2/images/moveit_demo.gif) |

Cómo compilarlo y lanzarlo: [`ros2/README.md`](ros2/README.md).

## Licencia

Este proyecto (CAD, documentación y código) se distribuye bajo la licencia
[Creative Commons Atribución 4.0 Internacional (CC BY 4.0)](LICENSE): puedes usarlo, modificarlo y compartirlo, incluso con fines comerciales, siempre que des crédito al autor.
