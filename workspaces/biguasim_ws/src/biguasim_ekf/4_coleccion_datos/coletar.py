#!/usr/bin/env python3
"""
Recolección de datos en BiguaSim (sin ROS) para evaluar los EKF.

Usa directamente la API de Python de BiguaSim (biguasim.make / env.step) y
graba, tick a tick, el ground truth (DynamicsSensor) y todos los sensores que
usan los filtros. Los sensores se graban LIMPIOS (sin ruido); el ruido se
inyecta después, en la evaluación, con semillas fijas -> se pueden hacer varias
corridas Monte Carlo sobre la misma trayectoria y comparar filtros en igualdad
de condiciones.

Dominios:
  subacuatico : BlueROV2, Pier-Harbor, cuadrado 15 m, 2 vueltas, 0.5 m/s,
                vuelta 1 a -3 m y vuelta 2 a -5 m, yaw alineado con el avance.
                Sensores: Dynamics(GT), IMU, DVL, Magnetómetro, Profundidad.
  aereo       : DJI Matrice, Pier-Harbor, cuadrado 30 m, 2 vueltas, 2 m/s,
                vuelta 1 a 5 m y vuelta 2 a 10 m, yaw alineado con el avance.
                Sensores: Dynamics(GT), IMU, Magnetómetro, GPS, DVL, Profundidad.

Uso:
  python3 coletar.py --dominio subacuatico
  python3 coletar.py --dominio aereo
  python3 coletar.py --dominio aereo --duracion-max 20     # prueba corta

Salida: datos/<dominio>.npz  (+ datos/<dominio>_gt.csv para inspección rápida)

Convenciones comprobadas con el simulador (ver README):
  * mundo: x, y horizontales, z hacia ARRIBA (profundidad negativa).
  * cuerpo: x adelante, y izquierda, z arriba (diestro).
  * IMU: fuerza específica (en reposo = [0, 0, +9.8]) y velocidad angular, en el cuerpo.
  * DVL: velocidad lineal en el cuerpo.  Magnetómetro: eje x global expresado en el cuerpo.
  * DynamicsSensor: [acc(3), vel(3), pos(3), acc_ang(3), vel_ang(3), quat x,y,z,w] en el mundo.
  * cmd_pos_yaw: [x, y, z, yaw_grados] absolutos.
"""
import argparse
import math
import os
import time

import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
TICKS_POR_SEG = 30

DOMINIOS = {
    'subacuatico': dict(
        agente='BlueROV2', inicio=[10.0, -301.0, -3.0], lado=15.0, vueltas=2,
        velocidad=0.5, alturas=[-3.0, -5.0], espera_esquina=4.0,
        sensores=[
            {"sensor_type": "IMUSensor", "socket": "COM", "Hz": 30},
            {"sensor_type": "DVLSensor", "socket": "COM", "Hz": 10,
             "configuration": {"ReturnRange": False}},
            {"sensor_type": "MagnetometerSensor", "socket": "COM", "Hz": 10},
            {"sensor_type": "DepthSensor", "socket": "COM", "Hz": 10},
        ]),
    'aereo': dict(
        agente='DjiMatrice', inicio=[10.0, -301.0, 5.0], lado=30.0, vueltas=2,
        velocidad=2.0, alturas=[5.0, 10.0], espera_esquina=3.0,
        sensores=[
            {"sensor_type": "IMUSensor", "socket": "COM", "Hz": 30},
            {"sensor_type": "DVLSensor", "socket": "COM", "Hz": 10,
             "configuration": {"ReturnRange": False}},
            {"sensor_type": "MagnetometerSensor", "socket": "COM", "Hz": 10},
            {"sensor_type": "DepthSensor", "socket": "COM", "Hz": 10},
            {"sensor_type": "GPSSensor", "socket": "COM", "Hz": 5,
             "configuration": {"Depth": 100}},
        ]),
}

# columnas que se graban para cada sensor (NaN cuando ese tick no trae dato)
TAM_SENSOR = {'IMUSensor': 6, 'DVLSensor': 3, 'MagnetometerSensor': 3,
              'DepthSensor': 1, 'GPSSensor': 3}


def construir_plan(cfg):
    """Lista de segmentos (t0, t1, p0, p1, yaw0, yaw1) en grados.

    Cuadrado con lados +x, +y, -x, -y.  En cada esquina el vehículo se detiene
    y gira (yaw) hasta la dirección del lado siguiente.  Cada vuelta usa la
    altura/profundidad de cfg['alturas'][vuelta]; el cambio de altura ocurre
    durante el primer lado de esa vuelta.
    """
    x0, y0, _ = cfg['inicio']
    L, v, esp = cfg['lado'], cfg['velocidad'], cfg['espera_esquina']
    esquinas = [(x0, y0), (x0 + L, y0), (x0 + L, y0 + L), (x0, y0 + L), (x0, y0)]
    yaws = [0.0, 90.0, 180.0, 270.0]
    segs, t = [], 0.0
    z_prev = cfg['inicio'][2]
    yaw_prev = 0.0
    # estabilización inicial
    segs.append((t, t + 3.0, (x0, y0, z_prev), (x0, y0, z_prev), 0.0, 0.0)); t += 3.0
    for vuelta in range(cfg['vueltas']):
        z = cfg['alturas'][vuelta % len(cfg['alturas'])]
        for k in range(4):
            yaw_obj = yaws[k] + 360.0 * vuelta
            # giro en la esquina
            if abs(yaw_obj - yaw_prev) > 1e-6:
                p = (esquinas[k][0], esquinas[k][1], z_prev)
                segs.append((t, t + esp, p, p, yaw_prev, yaw_obj)); t += esp
                yaw_prev = yaw_obj
            pa = (esquinas[k][0], esquinas[k][1], z_prev)
            z_fin = z if k == 0 else z_prev
            pb = (esquinas[k + 1][0], esquinas[k + 1][1], z_fin)
            dur = max(L, abs(z_fin - z_prev) * 3) / v
            segs.append((t, t + dur, pa, pb, yaw_prev, yaw_prev)); t += dur
            z_prev = z_fin
    # parada final
    p = (x0, y0, z_prev)
    segs.append((t, t + 4.0, p, p, yaw_prev, yaw_prev)); t += 4.0
    return segs, t


def referencia(segs, t):
    for (t0, t1, pa, pb, ya, yb) in segs:
        if t <= t1:
            s = 0.0 if t1 <= t0 else min(max((t - t0) / (t1 - t0), 0.0), 1.0)
            s = 0.5 - 0.5 * math.cos(math.pi * s)       # arranque/frenado suave
            p = [pa[i] + s * (pb[i] - pa[i]) for i in range(3)]
            return p, ya + s * (yb - ya)
    t0, t1, pa, pb, ya, yb = segs[-1]
    return list(pb), yb


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dominio', choices=list(DOMINIOS), required=True)
    ap.add_argument('--mundo', default='Pier-Harbor')
    ap.add_argument('--duracion-max', type=float, default=None,
                    help='cortar la grabación a estos segundos (pruebas)')
    ap.add_argument('--ver', action='store_true', help='mostrar la ventana del simulador')
    ap.add_argument('--salida', default=os.path.join(AQUI, 'datos'))
    args = ap.parse_args()

    import biguasim  # import tardío: --help funciona sin el simulador

    cfg = DOMINIOS[args.dominio]
    sensores = [{"sensor_type": "DynamicsSensor",
                 "configuration": {"UseCOM": True, "UseRPY": False}}] + cfg['sensores']
    escenario = {
        "name": f"ekf_{args.dominio}", "package_name": "SkyDive", "world": args.mundo,
        "main_agent": "a0", "ticks_per_sec": TICKS_POR_SEG, "frames_per_sec": TICKS_POR_SEG,
        "agents": [{"agent_name": "a0", "agent_type": cfg['agente'], "sensors": sensores,
                    "dynamics": {"batch_size": 1}, "control_abstraction": "cmd_pos_yaw",
                    "location": cfg['inicio'], "rotation": [0, 0, 0]}],
    }
    segs, T = construir_plan(cfg)
    if args.duracion_max:
        T = min(T, args.duracion_max)
    n = int(T * TICKS_POR_SEG)
    print(f"[{args.dominio}] {cfg['agente']} en {args.mundo}: {T:.0f} s simulados, {n} ticks")

    nombres = [s['sensor_type'] for s in cfg['sensores']]
    gt = np.full((n, 19), np.nan)
    ref = np.full((n, 4), np.nan)
    datos = {s: np.full((n, TAM_SENSOR[s]), np.nan) for s in nombres}

    env = biguasim.make(scenario_cfg=escenario, show_viewport=args.ver)
    env.reset()
    t_pared = time.time()
    dt = 1.0 / TICKS_POR_SEG
    for i in range(n):
        p, yaw = referencia(segs, i * dt)
        yaw_cmd = (yaw + 180.0) % 360.0 - 180.0   # el controlador recibe yaw en [-180, 180)
        st = env.step([p[0], p[1], p[2], yaw_cmd])
        gt[i] = np.asarray(st['DynamicsSensor'], dtype=float).ravel()[:19]
        ref[i] = [p[0], p[1], p[2], yaw]
        for s in nombres:
            if s in st:
                datos[s][i] = np.asarray(st[s], dtype=float).ravel()[:TAM_SENSOR[s]]
        if i % 300 == 0:
            r = (i + 1) / (time.time() - t_pared)
            print(f"  t={i*dt:6.1f}s  pos={np.round(gt[i, 6:9], 2)}  ({r:.1f} ticks/s)", flush=True)

    os.makedirs(args.salida, exist_ok=True)
    salida = os.path.join(args.salida, f'{args.dominio}.npz')
    t = np.arange(n) * dt
    np.savez_compressed(
        salida, t=t, gt=gt, ref=ref, agente=cfg['agente'], mundo=args.mundo,
        **{s: datos[s] for s in nombres})
    np.savetxt(os.path.join(args.salida, f'{args.dominio}_gt.csv'),
               np.column_stack([t, gt[:, 6:9], gt[:, 3:6], gt[:, 15:19]]), delimiter=',',
               header='t,x,y,z,vx,vy,vz,qx,qy,qz,qw', comments='', fmt='%.5f')
    print(f"Guardado {salida} ({time.time() - t_pared:.0f} s de reloj)")


if __name__ == '__main__':
    main()
