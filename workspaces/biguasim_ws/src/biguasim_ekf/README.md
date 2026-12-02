# biguasim_ekf — filtros de Kalman para BiguaSim, ordenados y evaluados

```
biguasim_ekf/
├── 1_ekf_ros2_robot_localization/   EKF estándar de ROS 2 (robot_localization) — SIN CAMBIOS
│   ├── config/ekf_original.yaml        copia exacta de src/ekf/src/biguasim_trajectory/config/ekf.yaml
│   ├── config/ekf_original_uav0.yaml   igual, solo cambian los tópicos auv0 -> uav0
│   └── launch/robot_localization.launch.py
├── 2_ekf_2d/  (paquete ROS 2 biguasim_ekf_2d)
│   ├── biguasim_ekf_2d/ekf_2d_original.py   SIN CAMBIOS (copia de src/ekf/ekf_node.py)
│   ├── biguasim_ekf_2d/ekf_2d_adaptado.py   CORREGIDO (nodo ROS 2)
│   ├── biguasim_ekf_2d/nucleo_2d.py         ecuaciones de ambos, sin ROS
│   └── launch/ekf_2d.launch.py              version:=original|adaptado|ambos
├── 3_ekf_3d/  (paquete ROS 2 biguasim_ekf_3d)
│   ├── biguasim_ekf_3d/ekf_3d_original.py   SIN CAMBIOS (copia de biguasim_trajectory/ekf_3d_node.py)
│   ├── biguasim_ekf_3d/ekf_3d_adaptado.py   CORREGIDO: ESKF 15 estados (nodo ROS 2)
│   ├── biguasim_ekf_3d/nucleo_3d.py         ecuaciones de ambos, sin ROS
│   └── launch/ekf_3d.launch.py              version:=original|adaptado|ambos  dominio:=subacuatico|aereo
├── 4_coleccion_datos/
│   ├── coletar.py                 graba trayectorias en BiguaSim (API Python, sin ROS)
│   └── datos/{subacuatico,aereo}.npz (+ _gt.csv)
└── 5_evaluacion/
    ├── comun.py                       ruido, ejecución de filtros, métricas, tablas, gráficas
    ├── subacuatico/evaluar_subacuatico.py
    ├── aereo/evaluar_aereo.py
    ├── correr_robot_localization.py   corre robot_localization con los mismos datos
    ├── */scripts_anteriores/          scripts de evaluación antiguos, sin cambios
    └── resultados/{subacuatico,aereo}/  tabla_comparacion.md/.csv + gráficas .png
```

## ¿De dónde sale cada EKF?

| Filtro | Origen | Estado aquí |
|---|---|---|
| **robot_localization** (`ekf_node`) | Paquete oficial de ROS 2 ([cra-ros-pkg/robot_localization](https://github.com/cra-ros-pkg/robot_localization)), se instala con `sudo apt install ros-jazzy-robot-localization`. Solo se configura con YAML. | Configuración original sin cambios. **No está instalado** en esta máquina. |
| **EKF 2D** | Escrito a mano en este proyecto: `src/ekf/ekf_node.py` (nodo `underwater_ekf_node`). | Original sin cambios + versión adaptada. |
| **EKF 3D** | Escrito a mano en este proyecto: `src/ekf/src/biguasim_trajectory/biguasim_trajectory/ekf_3d_node.py`. | Original sin cambios + versión adaptada. |
| ESKF aéreo de 15 estados | `src/ekf/avaliar_ekf_aereo_v2.py`, que es un script offline y no un nodo. | Copiado a `5_evaluacion/aereo/scripts_anteriores/`. El ESKF 3D adaptado sigue la misma idea. |

## Qué se corrigió

**EKF 2D** (detalles en `nucleo_2d.py`):
1. El original no tenía paso de corrección (`R_dvl` no se usaba). Era navegación a estima (dead-reckoning). → El adaptado corrige el yaw con el magnetómetro, compensado por inclinación y con gating χ².
2. Integraba el `gyro_z` crudo, así que un sesgo del giróscopo hace girar la trayectoria: el cuadrado sale como círculo. → El sesgo del giróscopo pasa a ser un estado del filtro.
3. Suponía el vehículo nivelado, pero el BlueROV2 cabecea unos 20° al avanzar. → Roll y pitch se estiman con un filtro complementario y la velocidad del DVL se rota con la actitud completa.
4. La posición inicial estaba fija en el código, `z` era siempre −1 y `dt` salía del reloj de pared. → La posición inicial viene de un parámetro o de la primera odometría, `z` sale del sensor de profundidad y `dt` de las marcas de tiempo.

**EKF 3D** (detalles en `nucleo_3d.py`):
1. Corregía la actitud con `msg.orientation` del IMU, pero el IMUSensor de BiguaSim no publica orientación: llega la identidad. **El filtro arrastraba roll, pitch y yaw a 0** todo el tiempo.
2. No usaba el giróscopo, no estimaba sesgos y su Jacobiana estaba incompleta.
3. → El adaptado es un ESKF de 15 estados `[p, v, q, b_a, b_g]`. La actitud se propaga con el giróscopo y se corrige con:
   - **subacuático:** DVL, profundidad y magnetómetro;
   - **aéreo:** GPS, barómetro y magnetómetro.

   Usa gating χ² y la forma de Joseph. La actitud inicial sale del acelerómetro y el magnetómetro, no del ground truth.

## Cómo reproducir

```bash
# 1) datos (simulador BiguaSim, ~5 min subacuático, ~3 min aéreo)
python3 4_coleccion_datos/coletar.py --dominio subacuatico
python3 4_coleccion_datos/coletar.py --dominio aereo

# 2) evaluación (20 corridas Monte Carlo, segundos)
python3 5_evaluacion/subacuatico/evaluar_subacuatico.py
python3 5_evaluacion/aereo/evaluar_aereo.py

# 3) (opcional) añadir robot_localization a las tablas
sudo apt install ros-jazzy-robot-localization
source /opt/ros/jazzy/setup.bash
python3 5_evaluacion/correr_robot_localization.py --dominio subacuatico
python3 5_evaluacion/correr_robot_localization.py --dominio aereo
# ...y repetir el paso 2

# nodos ROS 2 con el simulador en vivo
colcon build --symlink-install --base-paths src/biguasim_ekf
ros2 launch biguasim_ekf_2d ekf_2d.launch.py version:=ambos
ros2 launch biguasim_ekf_3d ekf_3d.launch.py version:=ambos dominio:=subacuatico agent_ros_id:=auv0_id0
```

> `src/ekf/src/` contiene copias de los paquetes del workspace. Por eso un `colcon build` normal
> encuentra paquetes con nombre duplicado. Usa `--base-paths`, o crea `src/ekf/COLCON_IGNORE`.

## Trayectorias recolectadas

| Dominio | Vehículo | Trayectoria | Duración | Sensores grabados |
|---|---|---|---|---|
| Subacuático | BlueROV2 | Cuadrado de 15 m, 2 vueltas: la primera a −3 m y la segunda a −5 m. Yaw alineado con el avance. | 275 s, 66 m | GT, IMU 30 Hz, DVL 10 Hz, magnetómetro 10 Hz, profundidad 10 Hz |
| Aéreo | DJI Matrice | Cuadrado de 30 m, 2 vueltas: la primera a 5 m y la segunda a 10 m. | 148 s, 260 m | GT, IMU 30 Hz, DVL 10 Hz, magnetómetro 10 Hz, altímetro 10 Hz, GPS 5 Hz |

El BlueROV2 no sigue la referencia con exactitud y redondea las esquinas. Da igual, porque la comparación siempre es contra el ground truth real.

**Ruido de sensores** (inyectado en la evaluación con semillas fijas; los datos se graban limpios):

| Sensor | Ruido |
|---|---|
| Acelerómetro | 0.02 m/s² blanco + sesgo N(0, 0.03) + paseo aleatorio |
| Giróscopo | 0.003 rad/s blanco + sesgo N(0, 0.01 rad/s ≈ 0.57°/s) + paseo aleatorio |
| DVL | 0.02 m/s |
| Magnetómetro | 0.01 (≈ 0.6°) |
| Profundidad | 0.05 m |
| Barómetro | 0.3 m |
| GPS | 1 m horizontal, 2 m vertical |

**Convenciones verificadas en el simulador:**
- Mundo con z hacia arriba.
- Cuerpo con x hacia delante, y a la izquierda y z hacia arriba (diestro).
- El IMU da la fuerza específica: en reposo, `[0, 0, +9.8]`.
- El magnetómetro da el eje x global expresado en el cuerpo.
- `cmd_pos_yaw` recibe `[x, y, z, yaw en grados]`.

## Resultados y gráficas

Están en `5_evaluacion/resultados/<dominio>/`: `tabla_comparacion.md` y `.csv`, más las gráficas `trayectorias.png`, `error_tiempo.png` y `resumen_barras.png`.

Notas para leerlos:
- El sensor de profundidad está unos 10 cm por encima del centro de masa. Por eso los filtros que lo usan tienen RMSE Z ≈ 0.09–0.1 m.
- En el aire, el DVL de BiguaSim mide igual de bien que bajo el agua. Eso no es realista para un dron, así que la configuración aérea de referencia es la de GPS.
