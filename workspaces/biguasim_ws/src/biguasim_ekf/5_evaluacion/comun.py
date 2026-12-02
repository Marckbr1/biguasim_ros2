"""
Código común de evaluación (subacuático y aéreo).

  * carga los datos grabados por 4_coleccion_datos/coletar.py
  * inyecta ruido de sensores (perfil MEMS, semillas fijas -> Monte Carlo)
  * reproduce cada filtro tick a tick con los MISMOS datos
  * calcula métricas, escribe tablas (Markdown + CSV) y gráficas

Los filtros se importan de los paquetes ROS 2 (núcleos sin ROS), así que la
evaluación usa exactamente las mismas ecuaciones que los nodos.
"""
import csv
import math
import os
import sys
import time
from dataclasses import dataclass, field

import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
sys.path.insert(0, os.path.join(RAIZ, '2_ekf_2d'))
sys.path.insert(0, os.path.join(RAIZ, '3_ekf_3d'))

from biguasim_ekf_2d.nucleo_2d import EKF2DOriginal, EKF2DAdaptado  # noqa: E402
from biguasim_ekf_3d.nucleo_3d import EKF3DOriginal, ESKF3D, quaternion_to_euler  # noqa: E402

DATOS = os.path.join(RAIZ, '4_coleccion_datos', 'datos')
RESULTADOS = os.path.join(AQUI, 'resultados')
DT = 1.0 / 30.0


# ------------------------------------------------------------------ ruido
@dataclass
class PerfilRuido:
    """Perfil de sensores 'MEMS de gama media' (documentado en el README)."""
    acc_blanco: float = 0.02        # m/s^2 por muestra
    acc_sesgo: float = 0.03         # m/s^2, sesgo constante por corrida (sigma)
    acc_rw: float = 1e-3            # m/s^2/sqrt(s)
    gyro_blanco: float = 0.003      # rad/s por muestra
    gyro_sesgo: float = 0.01        # rad/s (~0.57 grados/s) sesgo por corrida (sigma)
    gyro_rw: float = 1e-4           # rad/s/sqrt(s)
    dvl: float = 0.02               # m/s
    mag: float = 0.01               # unidades del vector unitario (~0.6 grados)
    profundidad: float = 0.05       # m
    altimetro: float = 0.30         # m (barómetro, aéreo)
    gps_h: float = 1.0              # m
    gps_v: float = 2.0              # m


SIN_RUIDO = PerfilRuido(**{k: 0.0 for k in PerfilRuido.__dataclass_fields__})


def cargar(dominio):
    ruta = os.path.join(DATOS, f'{dominio}.npz')
    if not os.path.exists(ruta):
        raise SystemExit(f'No existe {ruta}. Ejecuta primero:\n'
                         f'  python3 4_coleccion_datos/coletar.py --dominio {dominio}')
    d = dict(np.load(ruta, allow_pickle=False))
    return d


def ensuciar(d, semilla, perfil: PerfilRuido):
    """Devuelve una copia de los sensores con ruido; NaN se conserva."""
    rng = np.random.default_rng(semilla)
    out = {}
    n = len(d['t'])

    imu = d['IMUSensor'].copy()
    ok = ~np.isnan(imu[:, 0])
    b_a = rng.normal(0, perfil.acc_sesgo, 3) + np.cumsum(rng.normal(0, perfil.acc_rw * math.sqrt(DT), (n, 3)), 0)
    b_g = rng.normal(0, perfil.gyro_sesgo, 3) + np.cumsum(rng.normal(0, perfil.gyro_rw * math.sqrt(DT), (n, 3)), 0)
    imu[:, 0:3] += b_a + rng.normal(0, perfil.acc_blanco, (n, 3))
    imu[:, 3:6] += b_g + rng.normal(0, perfil.gyro_blanco, (n, 3))
    imu[~ok] = np.nan
    out['IMUSensor'] = imu
    out['sesgo_gyro'] = b_g

    def blanco(nombre, sigma):
        if nombre not in d:
            return
        x = d[nombre].copy()
        out[nombre] = x + rng.normal(0, 1, x.shape) * sigma
    blanco('DVLSensor', perfil.dvl)
    blanco('MagnetometerSensor', perfil.mag)
    if 'GPSSensor' in d:
        g = d['GPSSensor'].copy()
        g[:, 0:2] += rng.normal(0, perfil.gps_h, (n, 2))
        g[:, 2] += rng.normal(0, perfil.gps_v, n)
        out['GPSSensor'] = g
    if 'DepthSensor' in d:
        sigma = perfil.profundidad if d['gt'][0, 8] < 0 else perfil.altimetro
        out['DepthSensor'] = d['DepthSensor'] + rng.normal(0, sigma, d['DepthSensor'].shape)
    return out


# ------------------------------------------------------------- adaptadores
# Cada adaptador recibe los eventos de un tick y devuelve (pos[3], yaw).
class Adaptador:
    nombre = ''
    def __init__(self, d0):
        pass
    def tick(self, t, s, gt_tick):
        raise NotImplementedError


class A2DOriginal(Adaptador):
    def __init__(self, d0):
        self.f = EKF2DOriginal()
    def tick(self, t, s, g):
        if s.get('imu') is not None:
            self.f.imu(t, s['imu'][0:3], s['imu'][3:6])
        if s.get('dvl') is not None:
            self.f.dvl(t, s['dvl'])
        return self.f.pose()


class A2DAdaptado(Adaptador):
    def __init__(self, d0):
        p0 = d0['gt'][0, 6:9]
        self.f = EKF2DAdaptado(x0=p0[0], y0=p0[1], z0=p0[2])
    def tick(self, t, s, g):
        if s.get('imu') is not None:
            self.f.imu(t, s['imu'][0:3], s['imu'][3:6])
        if s.get('dvl') is not None:
            self.f.dvl(t, s['dvl'])
        if s.get('mag') is not None:
            self.f.magnetometro(t, s['mag'])
        if s.get('dep') is not None:
            self.f.profundidad(t, s['dep'][0])
        return self.f.pose()


class A3DOriginal(Adaptador):
    """Recibe en msg.orientation lo que publica el bridge para IMUSensor: identidad."""
    def __init__(self, d0, use_dvl=True):
        self.f = EKF3DOriginal(use_dvl=use_dvl)
    def tick(self, t, s, g):
        self.f.gt(t, g[6:9], g[15:19])
        if s.get('imu') is not None:
            self.f.imu(t, s['imu'][0:3], s['imu'][3:6], (0.0, 0.0, 0.0, 1.0))
        if s.get('dvl') is not None:
            self.f.dvl(t, s['dvl'])
        return self.f.pose()


class A3DAdaptado(Adaptador):
    def __init__(self, d0, usar=('dvl', 'dep', 'mag')):
        self.f = ESKF3D(p0=d0['gt'][0, 6:9])
        self.usar = usar
    def tick(self, t, s, g):
        if s.get('imu') is not None:
            self.f.imu(t, s['imu'][0:3], s['imu'][3:6])
        if 'mag' in self.usar and s.get('mag') is not None:
            self.f.magnetometro(t, s['mag'])
        if 'dvl' in self.usar and s.get('dvl') is not None:
            self.f.dvl(t, s['dvl'])
        if 'dep' in self.usar and s.get('dep') is not None:
            self.f.profundidad(t, s['dep'][0])
        if 'alt' in self.usar and s.get('dep') is not None:
            self.f.altimetro(t, s['dep'][0])
        if 'gps' in self.usar and s.get('gps') is not None:
            self.f.gps(t, s['gps'])
        if not self.f.att_inicializada:
            return np.full(3, np.nan), np.nan
        return self.f.pose()


@dataclass
class Filtro:
    clave: str          # id corto (archivos)
    etiqueta: str       # nombre en tablas/gráficas
    sensores: str       # qué usa
    fabrica: object     # d0 -> Adaptador
    color: str
    trazo: str = '-'    # '--' para los originales (codificación secundaria)


# --------------------------------------------------------------- ejecución
def ejecutar(filtro: Filtro, d, s_ruido):
    n = len(d['t'])
    est = np.full((n, 4), np.nan)
    a = filtro.fabrica(d)
    imu, dvl = s_ruido['IMUSensor'], s_ruido.get('DVLSensor')
    mag, dep, gps = s_ruido.get('MagnetometerSensor'), s_ruido.get('DepthSensor'), s_ruido.get('GPSSensor')

    def fila(arr, i):
        if arr is None:
            return None
        r = arr[i]
        return None if np.isnan(r[0]) else r

    t0 = time.perf_counter()
    for i in range(n):
        ev = {'imu': fila(imu, i), 'dvl': fila(dvl, i), 'mag': fila(mag, i),
              'dep': fila(dep, i), 'gps': fila(gps, i)}
        p, yaw = a.tick(d['t'][i], ev, d['gt'][i])
        est[i, 0:3] = p
        est[i, 3] = yaw
    us_tick = (time.perf_counter() - t0) / n * 1e6
    return est, us_tick, a


def yaw_gt(d):
    q = d['gt'][:, 15:19]
    return np.array([quaternion_to_euler(*qi)[2] for qi in q])


def metricas(d, est, us_tick):
    gt = d['gt'][:, 6:9]
    ok = ~np.isnan(est[:, 0])
    e3 = np.linalg.norm(est[ok, 0:3] - gt[ok], axis=1)
    eh = np.linalg.norm(est[ok, 0:2] - gt[ok, 0:2], axis=1)
    ez = est[ok, 2] - gt[ok, 2]
    dyaw = np.angle(np.exp(1j * (est[ok, 3] - yaw_gt(d)[ok])))
    dist = np.sum(np.linalg.norm(np.diff(gt[:, 0:2], axis=0), axis=1))
    return {
        'ATE RMSE 3D [m]': float(np.sqrt(np.mean(e3 ** 2))),
        'RMSE XY [m]': float(np.sqrt(np.mean(eh ** 2))),
        'RMSE Z [m]': float(np.sqrt(np.mean(ez ** 2))),
        'Error final 3D [m]': float(e3[-1]),
        'Error max 3D [m]': float(np.max(e3)),
        'Deriva XY [% dist]': float(100 * eh[-1] / max(dist, 1e-6)),
        'RMSE yaw [grados]': float(np.degrees(np.sqrt(np.mean(dyaw ** 2)))),
        'Costo [us/tick]': float(us_tick),
    }


METRICAS_TABLA = ['ATE RMSE 3D [m]', 'RMSE XY [m]', 'RMSE Z [m]', 'Error final 3D [m]',
                  'Error max 3D [m]', 'Deriva XY [% dist]', 'RMSE yaw [grados]', 'Costo [us/tick]']


# ---------------------------------------------------------- robot_localization
def cargar_robot_localization(dominio, d):
    """Si existe la salida de correr_robot_localization.py, la interpola a los ticks."""
    ruta = os.path.join(RESULTADOS, dominio, 'robot_localization_semilla0.csv')
    if not os.path.exists(ruta):
        return None
    r = np.loadtxt(ruta, delimiter=',', skiprows=1)
    if r.ndim != 2 or len(r) < 10:
        return None
    t, x, y, z, qx, qy, qz, qw = r.T[:8]
    yaw = np.unwrap(np.array([quaternion_to_euler(*q)[2] for q in zip(qx, qy, qz, qw)]))
    est = np.full((len(d['t']), 4), np.nan)
    dentro = (d['t'] >= t[0]) & (d['t'] <= t[-1])
    for k, v in enumerate((x, y, z, yaw)):
        est[dentro, k] = np.interp(d['t'][dentro], t, v)
    est[:, 3] = np.angle(np.exp(1j * est[:, 3]))
    return est


# ------------------------------------------------------------------ evaluar
def evaluar(dominio, filtros, n_semillas=20, titulo=''):
    d = cargar(dominio)
    salida = os.path.join(RESULTADOS, dominio)
    os.makedirs(salida, exist_ok=True)
    dist = float(np.sum(np.linalg.norm(np.diff(d['gt'][:, 6:8], axis=0), axis=1)))
    print(f'[{dominio}] {str(d["agente"])}  duración {d["t"][-1]:.0f} s, '
          f'distancia recorrida {dist:.0f} m, {n_semillas} corridas Monte Carlo')

    perfil = PerfilRuido()
    mc = {f.clave: [] for f in filtros}
    curvas = {f.clave: [] for f in filtros}      # error 3D vs t por semilla
    ejemplo = {}                                  # semilla 0
    limpio = {}
    for f in filtros:
        est, us, _ = ejecutar(f, d, ensuciar(d, 0, SIN_RUIDO))
        limpio[f.clave] = metricas(d, est, us)
    for sem in range(n_semillas):
        s = ensuciar(d, sem, perfil)
        for f in filtros:
            est, us, a = ejecutar(f, d, s)
            mc[f.clave].append(metricas(d, est, us))
            curvas[f.clave].append(np.linalg.norm(est[:, 0:3] - d['gt'][:, 6:9], axis=1))
            if sem == 0:
                ejemplo[f.clave] = est
        print(f'  semilla {sem + 1}/{n_semillas} lista', end='\r', flush=True)
    print()

    # robot_localization (opcional, solo semilla 0: corre en ROS en tiempo real)
    rl = cargar_robot_localization(dominio, d)
    extra = []
    if rl is not None:
        extra.append(Filtro('robot_localization', 'robot_localization (ROS 2, sin cambios)',
                            'IMU + DVL', None, '#ee7fac', '--'))
        m = metricas(d, rl, float('nan'))
        mc['robot_localization'] = [m]
        limpio['robot_localization'] = None
        ejemplo['robot_localization'] = rl
        curvas['robot_localization'] = [np.linalg.norm(rl[:, 0:3] - d['gt'][:, 6:9], axis=1)]
    todos = list(filtros) + extra

    escribir_tablas(dominio, todos, mc, limpio, salida, n_semillas, dist, d, titulo, rl is not None)
    graficar(dominio, todos, d, ejemplo, curvas, mc, salida, titulo)
    return mc


def _fmt(v):
    if v is None or (isinstance(v, float) and math.isnan(v)):
        return '—'
    return f'{v:.3f}' if abs(v) < 100 else f'{v:.0f}'


def escribir_tablas(dominio, filtros, mc, limpio, salida, n_sem, dist, d, titulo, hay_rl):
    filas_csv = []
    md = [f'# {titulo}\n',
          f'Agente **{str(d["agente"])}**, mundo {str(d["mundo"])}, {d["t"][-1]:.0f} s, '
          f'{dist:.0f} m recorridos.  ',
          f'Ruido de sensores: perfil MEMS de gama media (ver README), {n_sem} corridas '
          f'Monte Carlo. Valores: **media ± desviación estándar**.\n',
          '## Tabla 1 — Con ruido de sensores (Monte Carlo)\n']
    cab = '| Filtro | Sensores | ' + ' | '.join(METRICAS_TABLA) + ' |'
    md += [cab, '|' + '---|' * (len(METRICAS_TABLA) + 2)]
    for f in filtros:
        vals = mc[f.clave]
        celdas = []
        for m in METRICAS_TABLA:
            arr = np.array([v[m] for v in vals])
            if len(arr) > 1:
                celdas.append(f'{_fmt(arr.mean())} ± {_fmt(arr.std())}')
            else:
                celdas.append(_fmt(arr[0]) + (' (1 corrida)' if m == METRICAS_TABLA[0] else ''))
            filas_csv.append([dominio, f.etiqueta, 'con_ruido', m, float(np.nanmean(arr)),
                              float(np.nanstd(arr)) if len(arr) > 1 else '', len(arr)])
        md.append(f'| {f.etiqueta} | {f.sensores} | ' + ' | '.join(celdas) + ' |')

    md += ['\n## Tabla 2 — Sensores ideales (sin ruido)\n',
           'Muestra el error que es propio del modelo/algoritmo y no del ruido.\n',
           '| Filtro | ' + ' | '.join(METRICAS_TABLA[:-1]) + ' |',
           '|' + '---|' * len(METRICAS_TABLA)]
    for f in filtros:
        m = limpio.get(f.clave)
        if m is None:
            md.append(f'| {f.etiqueta} | ' + ' | '.join(['—'] * (len(METRICAS_TABLA) - 1)) + ' |')
            continue
        md.append(f'| {f.etiqueta} | ' + ' | '.join(_fmt(m[k]) for k in METRICAS_TABLA[:-1]) + ' |')
        for k in METRICAS_TABLA:
            filas_csv.append([dominio, f.etiqueta, 'sin_ruido', k, m[k], '', 1])

    if not hay_rl:
        md += ['\n> **robot_localization** no aparece: no está instalado. Instálalo con '
               '`sudo apt install ros-jazzy-robot-localization`, ejecuta '
               f'`python3 5_evaluacion/correr_robot_localization.py --dominio {dominio}` '
               'y vuelve a correr esta evaluación.']
    md += ['\n## Gráficas\n',
           '![Trayectorias](trayectorias.png)\n', '![Error en el tiempo](error_tiempo.png)\n',
           '![Resumen](resumen_barras.png)\n']
    with open(os.path.join(salida, 'tabla_comparacion.md'), 'w') as fh:
        fh.write('\n'.join(md) + '\n')
    with open(os.path.join(salida, 'tabla_comparacion.csv'), 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['dominio', 'filtro', 'condicion', 'metrica', 'media', 'desv_std', 'n_corridas'])
        w.writerows(filas_csv)
    print('\n'.join(md[:4 + 2 + len(filtros)]))


# ------------------------------------------------------------------ gráficas
TINTA = '#191919'
TINTA2 = '#666666'
REJILLA = '#e6e6e6'


def _estilo(ax):
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    for s in ('left', 'bottom'):
        ax.spines[s].set_color('#bbbbbb')
    ax.tick_params(colors=TINTA2, labelsize=9)
    ax.grid(True, color=REJILLA, lw=0.8)
    ax.set_axisbelow(True)
    ax.xaxis.label.set_color(TINTA2)
    ax.yaxis.label.set_color(TINTA2)
    ax.title.set_color(TINTA)


def graficar(dominio, filtros, d, ejemplo, curvas, mc, salida, titulo):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.size': 10, 'axes.titlesize': 12, 'axes.titleweight': 'bold',
                         'figure.facecolor': 'white', 'axes.facecolor': 'white'})
    gt = d['gt'][:, 6:9]
    t = d['t']

    # 1) trayectorias XY + altura/profundidad
    fig, (ax, az) = plt.subplots(1, 2, figsize=(15, 6.5), gridspec_kw={'width_ratios': [1.15, 1]})
    ax.plot(gt[:, 0], gt[:, 1], color=TINTA, lw=3, label='Ground truth', zorder=10)
    az.plot(t, gt[:, 2], color=TINTA, lw=3, label='Ground truth', zorder=10)
    for f in filtros:
        e = ejemplo[f.clave]
        ax.plot(e[:, 0], e[:, 1], f.trazo, color=f.color, lw=2, label=f.etiqueta)
        az.plot(t, e[:, 2], f.trazo, color=f.color, lw=2, label=f.etiqueta)
    ax.plot(*gt[0, 0:2], 'o', color=TINTA, ms=9, zorder=11)
    ax.annotate('inicio', gt[0, 0:2], xytext=(-8, 8), textcoords='offset points', ha='right', color=TINTA2)
    lo, hi = gt[:, 0:2].min(0), gt[:, 0:2].max(0)
    pad = 0.25 * (hi - lo).max()
    lo, hi = lo - pad, hi + pad
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(lo[1], hi[1])
    fuera = []
    for f in filtros:
        e = ejemplo[f.clave][:, 0:2]
        e = e[~np.isnan(e).any(1)]
        if len(e) and ((e < lo) | (e > hi)).any():
            fuera.append(f'{f.etiqueta}: error final {np.linalg.norm(e[-1] - gt[-1, 0:2]):.0f} m')
    if fuera:
        ax.text(0.01, 0.01, 'Fuera de la vista:\n' + '\n'.join(fuera), transform=ax.transAxes,
                ha='left', va='bottom', color=TINTA2, fontsize=8.5,
                bbox=dict(fc='white', ec='#dddddd', boxstyle='round,pad=0.4'))
    ax.set_aspect('equal')
    ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')
    ax.set_title('Trayectoria en planta (semilla 0)')
    zr = np.ptp(gt[:, 2])
    az.set_ylim(gt[:, 2].min() - max(2, zr), gt[:, 2].max() + max(2, zr))
    az.text(0.99, 0.01, 'eje recortado alrededor del ground truth', transform=az.transAxes,
            ha='right', va='bottom', color=TINTA2, fontsize=8)
    az.set_xlabel('tiempo [s]')
    az.set_ylabel('z [m] (' + ('profundidad' if gt[0, 2] < 0 else 'altura') + ')')
    az.set_title('Altura / profundidad')
    for a in (ax, az):
        _estilo(a)
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.1), ncol=2, fontsize=9, frameon=False)
    fig.suptitle(titulo, fontsize=14, fontweight='bold', color=TINTA)
    fig.tight_layout()
    fig.savefig(os.path.join(salida, 'trayectorias.png'), dpi=150)
    plt.close(fig)

    # 2) error 3D vs tiempo: media Monte Carlo ± desviación (banda)
    fig, axs = plt.subplots(1, 2, figsize=(15, 5.5))
    for k, (a, log) in enumerate(zip(axs, (False, True))):
        for f in filtros:
            c = np.array(curvas[f.clave])
            m = np.nanmean(c, 0)
            a.plot(t, m, f.trazo, color=f.color, lw=2, label=f.etiqueta)
            if len(c) > 1:
                sd = np.nanstd(c, 0)
                a.fill_between(t, np.maximum(m - sd, 1e-3), m + sd, color=f.color, alpha=0.15, lw=0)
        a.set_xlabel('tiempo [s]')
        a.set_ylabel('error de posición 3D [m]')
        if log:
            a.set_yscale('log')
            a.set_title('Error 3D (escala log)')
        else:
            a.set_title('Error 3D: media ± 1σ (Monte Carlo)')
        _estilo(a)
    axs[0].legend(loc='upper left', fontsize=9, frameon=False)
    fig.tight_layout()
    fig.savefig(os.path.join(salida, 'error_tiempo.png'), dpi=150)
    plt.close(fig)

    # 3) barras: ATE RMSE y RMSE yaw (dos gráficas, dos ejes independientes)
    fig, axs = plt.subplots(1, 2, figsize=(15, 0.9 * len(filtros) + 2.2))
    for a, m, unidad in zip(axs, ('ATE RMSE 3D [m]', 'RMSE yaw [grados]'), ('m', '°')):
        nombres, medias, sds, colores = [], [], [], []
        for f in filtros:
            arr = np.array([v[m] for v in mc[f.clave]])
            nombres.append(f.etiqueta); medias.append(np.mean(arr))
            sds.append(np.std(arr) if len(arr) > 1 else 0); colores.append(f.color)
        y = np.arange(len(nombres))[::-1]
        a.barh(y, medias, xerr=sds, color=colores, height=0.6,
               error_kw={'ecolor': TINTA2, 'lw': 1, 'capsize': 3})
        for yi, v, sd in zip(y, medias, sds):
            a.text(v + sd, yi + 0.36, f'{v:.2f} {unidad}', va='bottom', ha='right',
                   color=TINTA, fontsize=9)
        a.set_yticks(y, nombres)
        a.set_xscale('log')
        a.set_title(m + ' (escala log)')
        _estilo(a)
        a.set_xlim(right=max(medias) * 8)
    fig.tight_layout()
    fig.savefig(os.path.join(salida, 'resumen_barras.png'), dpi=150)
    plt.close(fig)
