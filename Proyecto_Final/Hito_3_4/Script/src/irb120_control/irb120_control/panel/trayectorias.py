"""Planificación y dinámica estimada fuera de línea; no envía órdenes al robot."""
import math

import numpy as np

import sys
from irb120_conexion.rutas import PROJECT


def _modelo():
    """Carga los módulos originales del Hito 2 desde la raíz del proyecto."""
    if PROJECT is None:
        raise RuntimeError('No se encontró el proyecto para cargar el modelo Hito 2.')
    path = str(PROJECT / 'hito2')
    if path not in sys.path:
        sys.path.insert(0, path)
    from irb120 import dh, jacobian, dynamics, dynamics_1r, lspb
    return dh, jacobian, dynamics, dynamics_1r, lspb


def _vector_grados(valor, nombre):
    if not isinstance(valor, (list, tuple)) or len(valor) != 6:
        raise ValueError(f'{nombre} debe contener seis ángulos en grados.')
    if any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in valor):
        raise ValueError(f'{nombre} debe contener números finitos.')
    vector = np.asarray(valor, dtype=float)
    limites = _modelo()[0].JOINT_LIMITS_DEG
    if np.any(vector < limites[:, 0]) or np.any(vector > limites[:, 1]):
        raise ValueError(f'{nombre} está fuera de los límites nominales del modelo.')
    return np.deg2rad(vector)


def calcular_trayectoria(q0_deg, qf_deg, velocidad_pct=25, rampa_s=0.25,
                         muestras=101, pinza=False, herramienta='tcp'):
    """Plan LSPB y torque estimado; no ejecuta ni valida un movimiento real."""
    dh, jacobian, dynamics, dynamics_1r, lspb = _modelo()
    q0 = _vector_grados(q0_deg, 'q0')
    qf = _vector_grados(qf_deg, 'qf')
    for value, name in ((velocidad_pct, 'velocidad_pct'), (rampa_s, 'rampa_s')):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f'{name} debe ser un número finito.')
    if not isinstance(muestras, int) or isinstance(muestras, bool) or not 2 <= muestras <= 501:
        raise ValueError('muestras debe ser un entero entre 2 y 501.')
    if not isinstance(pinza, bool):
        raise ValueError('pinza debe ser booleano.')
    if herramienta not in ('tcp', 'brida'):
        raise ValueError('Seleccionar TCP o brida para calcular la trayectoria.')
    fk = dh.forward_kinematics_tcp if herramienta == 'tcp' else dh.forward_kinematics
    referencia = 'tcp' if herramienta == 'tcp' else 'tool0'
    vmax, _ = lspb.default_limits(velocidad_pct / 100.0, rampa_s)
    links = dynamics.LINKS if pinza else dynamics.LINKS_NO_GRIPPER
    if np.array_equal(q0, qf):
        duracion, mezcla, crucero = 0.0, 0.0, 0.0
        velocidad_crucero = np.zeros_like(q0)
        tiempos = np.zeros(muestras)
        q = np.repeat(q0[None, :], muestras, axis=0)
        dq = np.zeros_like(q)
        ddq = np.zeros_like(q)
    else:
        perfil = lspb.plan_lspb_trapezoidal(q0, qf, vmax, rampa_s)
        duracion, mezcla = perfil.tf, perfil.tb
        crucero = duracion - 2 * mezcla
        velocidad_crucero = perfil.cruise_velocity
        tiempos = np.linspace(0.0, duracion, muestras)
        if muestras >= 4:
            # Incluir los cambios de pendiente con el número de muestras solicitado.
            inicio = max(1, min(muestras - 3, round(mezcla / duracion * (muestras - 1))))
            fin = muestras - 1 - inicio
            tiempos = np.concatenate((np.linspace(0., mezcla, inicio, endpoint=False),
                                      np.linspace(mezcla, duracion - mezcla, fin - inicio, endpoint=False),
                                      np.linspace(duracion - mezcla, duracion, muestras - fin)))
        q, dq, ddq = perfil.sample_many(tiempos)
    torque = np.array([dynamics.inverse_dynamics(a, b, c, links) for a, b, c in zip(q, dq, ddq)])
    tcp = np.array([fk(a)[:3, 3] * 1000.0 for a in q])
    sigma = [float(np.linalg.svd(jacobian.geometric_jacobian(a, reference=referencia), compute_uv=False)[-1]) for a in q]
    reducido = dynamics_1r.shoulder_model(q0, links)
    torque_1r = reducido.torque(q[:, 1], ddq[:, 1])
    return {
        'q0_deg': np.rad2deg(q0).tolist(), 'qf_deg': np.rad2deg(qf).tolist(),
        'herramienta': herramienta, 'velocidad_pct': velocidad_pct, 'rampa_s': rampa_s, 'pinza': pinza,
        'duracion_s': duracion, 'mezcla_s': mezcla, 'crucero_s': crucero, 't_s': tiempos.tolist(),
        'velocidad_crucero_deg_s': np.rad2deg(velocidad_crucero).tolist(),
        'q_deg': np.rad2deg(q).tolist(), 'dq_deg_s': np.rad2deg(dq).tolist(),
        'ddq_deg_s2': np.rad2deg(ddq).tolist(), 'torque_nm': torque.tolist(),
        'pico_torque_nm': np.max(np.abs(torque), axis=0).tolist(),
        'tcp_mm': tcp.tolist(), 'sigma_min': sigma, 'torque_1r_j2_nm': torque_1r.tolist(),
        'metadatos': {
            'perfil': 'LSPB trapezoidal sincronizado', 'orden_juntas': [f'joint_{i}' for i in range(1, 7)],
            'modelo': 'DH clásico; parámetros inerciales CAD aproximados de Truc y Lam (2020), ec. 18',
            'punto': 'tool0 + 150 mm en Z' if herramienta == 'tcp' else 'tool0 (brida)',
            'pinza': 'SMC MHZ2-16D, 0.115 kg, centro aproximado' if pinza else 'sin pinza',
            'sigma_min': 'valor singular mínimo del Jacobiano geométrico mixto (m/rad y rad/rad); dependiente de escala',
            'modelo_1r': 'hombro con juntas 3–6 congeladas en q0; comparación aproximada',
            'supuestos': [
                'Sin fricción, actuadores, reductores, cargas externas ni identificación experimental.',
                'Velocidad nominal LSPB: porcentaje de velocidades máximas por eje del Hito 2; no equivale al speeddata RAPID ni garantiza su temporización.',
                'La rampa ingresada es un máximo. Puede acortarse para alcanzar el crucero. La aceleración resultante se usa solo en el modelo.',
                'Torque calculado por dinámica inversa; no es torque medido ni validación para movimiento.',
                'Aceleración LSPB discontinua; en los extremos se usa el valor interior.',
                'Límites nominales de posición: aplicar límites operativos antes de cualquier movimiento.'
            ],
        },
    }
