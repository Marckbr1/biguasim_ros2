#!/usr/bin/env python3
"""
Evaluación SUBACUÁTICA (BlueROV2): compara todos los EKF contra el ground truth.

  python3 evaluar_subacuatico.py                 # 20 corridas Monte Carlo
  python3 evaluar_subacuatico.py --semillas 5    # más rápido

Salida en ../resultados/subacuatico/: tabla_comparacion.md/.csv, trayectorias.png,
error_tiempo.png, resumen_barras.png
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from comun import (Filtro, evaluar, A2DOriginal, A2DAdaptado, A3DOriginal,  # noqa: E402
                   A3DAdaptado)

FILTROS = [
    Filtro('ekf2d_original', 'EKF 2D original', 'IMU(gyro z) + DVL',
           A2DOriginal, '#f47230', '--'),
    Filtro('ekf2d_adaptado', 'EKF 2D adaptado', 'IMU + DVL + mag + prof.',
           A2DAdaptado, '#00b894'),
    Filtro('ekf3d_original', 'EKF 3D original', 'IMU + DVL',
           A3DOriginal, '#f2a600', '--'),
    Filtro('eskf3d_adaptado', 'ESKF 3D adaptado', 'IMU + DVL + mag + prof.',
           lambda d: A3DAdaptado(d, usar=('dvl', 'dep', 'mag')), '#257de0'),
]

if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--semillas', type=int, default=20)
    a = ap.parse_args()
    evaluar('subacuatico', FILTROS, a.semillas, 'Comparación EKF — subacuático (BlueROV2)')
