#!/usr/bin/env python3
"""
Evaluación AÉREA (DJI Matrice): compara los EKF 3D contra el ground truth.

Los EKF 2D no se evalúan aquí: son un modelo planar para vehículo submarino
con DVL (en un dron no hay DVL ni movimiento planar).

  python3 evaluar_aereo.py                 # 20 corridas Monte Carlo
  python3 evaluar_aereo.py --semillas 5

Filtros:
  * EKF 3D original (sin cambios): IMU + DVL. BiguaSim entrega DVL también en el
    aire, que es lo que usaba el nodo original con uav0 (use_dvl=True por defecto).
  * ESKF 3D adaptado, mismos sensores que el original (IMU + DVL + mag) -> compara
    algoritmo contra algoritmo.
  * ESKF 3D adaptado aéreo (IMU + GPS + barómetro + mag) -> la configuración
    realista para un dron.

Salida en ../resultados/aereo/
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from comun import Filtro, evaluar, A3DOriginal, A3DAdaptado  # noqa: E402

FILTROS = [
    Filtro('ekf3d_original', 'EKF 3D original', 'IMU + DVL',
           A3DOriginal, '#f2a600', '--'),
    Filtro('eskf3d_adaptado_dvl', 'ESKF 3D adaptado (IMU+DVL+mag)', 'IMU + DVL + mag',
           lambda d: A3DAdaptado(d, usar=('dvl', 'mag')), '#00b894'),
    Filtro('eskf3d_adaptado_gps', 'ESKF 3D adaptado aéreo (GPS)', 'IMU + GPS + baro + mag',
           lambda d: A3DAdaptado(d, usar=('gps', 'alt', 'mag')), '#257de0'),
]

if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--semillas', type=int, default=20)
    a = ap.parse_args()
    evaluar('aereo', FILTROS, a.semillas, 'Comparación EKF — aéreo (DJI Matrice)')
