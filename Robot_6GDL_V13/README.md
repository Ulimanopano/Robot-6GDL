# Robot 6 GDL, versión V13 (actual)

<img src="04_Documentacion/Reporte_Cinematica_LaTeX/render.png" alt="Robot V13 en Home" align="right" height="260">

Ensamble principal: [`Robot_6GDL_V13.SLDASM`](Robot_6GDL_V13.SLDASM). Regresar al [README principal](../README.md).

## Qué cambió respecto a V11

- **Aligerado:** 10 placas de aluminio 6061 de 1/4" con ventanas tipo armadura.
- **Control con joystick:** nuevo modelo `Robot_V13_CI_Joystick_rapido.slx` con cinemática inversa en línea y modos posición/orientación (botón A). Usa un visor 3D propio (`visor_robot_v13.m`) con STL ligeros en lugar de Mechanics Explorer, por eso es mucho más rápido.
- **Reporte de cinemática en LaTeX:** D-H modificado, matrices de transformación, cinemática directa (validada contra el CAD), inversa por desacoplo (8 soluciones), Jacobiano geométrico y singularidades.
- Los modelos de Simulink, el Live Script y el script de Python están actualizados a V13.

## Contenido

| Carpeta | Qué hay |
|---|---|
| `01_Links/` | Subensambles de cada eslabón: `base_link`, `link_1` … `link_6`. |
| `02_Piezas/` | Piezas propias (B = base, L1…L6 = eslabones, EF = ejes falsos) y subcarpetas `10_Motores`, `11_Baleros`, `12_Tornilleria` y `14_Electronica` (Raspberry Pi 5). |
| `03_STEP/` | STEP de la tornillería. |
| `04_Documentacion/` | Apuntes de cinemática directa (PDF), gráficas de par de los motores (`Torque_motores/`) y `Reporte_Cinematica_LaTeX/` (PDF, `.tex` y figuras). |
| `05_Matlab/` | Modelos de Simulink (`Robot_V13_DH`, `_Torque`, `_Dinamica`, `_CI_Joystick_rapido`), Live Script `Cinematica_directa_V13.mlx`, visor `visor_robot_v13.m`, más STEP y STL ligeros de cada eslabón. |
| `06_VSCode/` | `Robot_DH_Modificado.py`: editor de la tabla D-H modificada y cinemática directa simbólica (Python 3.10+ y SymPy), con el proyecto `Proyecto_DH_V13_buena.json`. |
| `Reset_Libre_a_Home.swb` | Macro de SolidWorks que regresa el ensamble a Home. |

## Uso rápido

1. En MATLAB R2025b, cambia la carpeta actual a `05_Matlab`.
2. Abre y ejecuta `Robot_V13_CI_Joystick_rapido.slx`.
3. Con un control conectado: las palancas izquierda y derecha mueven el robot, y el botón A cambia de modo. Sin control, el robot se queda quieto.
