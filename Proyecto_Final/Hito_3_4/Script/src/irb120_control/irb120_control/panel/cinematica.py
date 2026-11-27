"""Cinemática directa e inversa (Pieper) del Hito 2 aplicada al panel. Sin ROS."""
import math
import sys
from dataclasses import replace
from functools import lru_cache

from irb120_conexion.rutas import PROJECT
from irb120_control.rws_j6 import Refused
from irb120_control.panel.limites import BOUNDS, clean_target

# Punto cuya pose se muestra y se pide: el TCP del proyecto (150 mm sobre z de la brida) o la brida.
TOOLS = ('tcp', 'brida')


@lru_cache(maxsize=1)
def kinematics():
    """Modelo DH y Pieper del Hito 2 (los mismos que usa supervisor.py); sin duplicar fórmulas."""
    import numpy as np
    path = str(PROJECT / 'hito2')
    if path not in sys.path:
        sys.path.insert(0, path)
    from irb120 import dh, pieper, transforms
    return np, dh, pieper, transforms


def clean_tool(tool):
    if tool not in TOOLS:
        raise Refused('Herramienta desconocida: usar «tcp» o «brida».')
    return tool


def pose_of(q_deg, tool='tcp'):
    """Cinemática directa: [x, y, z en mm, roll, pitch, yaw en grados], R = Rz(yaw) Ry(pitch) Rx(roll)."""
    return list(_pose_of(tuple(q_deg), clean_tool(tool)))


@lru_cache(maxsize=256)
def _pose_of(q_deg, tool):
    np, dh, _, transforms = kinematics()
    forward = dh.forward_kinematics_tcp if tool == 'tcp' else dh.forward_kinematics
    transform = forward(np.deg2rad(q_deg))
    return tuple(float(v) for v in (*(transform[:3, 3] * 1000.), *transforms.matrix_to_rpy_deg(transform[:3, :3])))


def _ajustar_vuelta(candidate, reference_deg):
    """Aprovecha otra vuelta equivalente si la elegida por Pieper cae en el margen de RAPID."""
    if candidate.q is None:
        return candidate
    angles = list(candidate.q)
    for j, (lo, hi) in enumerate(BOUNDS):
        angle = math.degrees(angles[j])
        if lo <= angle <= hi:
            continue
        turns = range(math.ceil((lo - angle) / 360.), math.floor((hi - angle) / 360.) + 1)
        if turns:
            nearest = min(turns, key=lambda k: abs(angle + 360. * k - reference_deg[j]))
            angles[j] += math.tau * nearest
    return replace(candidate, q=tuple(angles))


def solve_pose(pose, reference_deg, tool='tcp'):
    """Cinemática inversa de Pieper para una pose [x, y, z mm, roll, pitch, yaw °].

    Devuelve las 8 ramas con el criterio de selección del proyecto (rank_candidates) respecto a
    la postura de referencia, y marca cuáles caben además en los límites con margen del panel.
    """
    np, dh, pieper, transforms = kinematics()
    clean_tool(tool)
    if not isinstance(pose, (list, tuple)) or len(pose) != 6 or any(
            isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in pose):
        raise Refused('Se esperan seis números: X, Y, Z en mm y roll, pitch, yaw en grados.')
    if any(abs(v) > 2000. for v in pose[:3]) or any(abs(v) > 360. for v in pose[3:]):
        raise Refused('Pose fuera de rango: posición hasta ±2000 mm y ángulos hasta ±360°.')
    x, y, z = (v / 1000. for v in pose[:3])
    try:
        target = transforms.pose_from_xyz_rpy_deg(x, y, z, *pose[3:])
        if tool == 'brida':  # analyze_pose recibe la pose del TCP: T_tcp = T_brida · Tz(150 mm)
            target = target @ dh.tcp_transform()
        reference = np.deg2rad(reference_deg)
        report = pieper.analyze_pose(target, reference)
        report = replace(report, candidates=tuple(_ajustar_vuelta(c, reference_deg) for c in report.candidates))
        decisions = pieper.rank_candidates(report, reference)
    except (ValueError, FloatingPointError, np.linalg.LinAlgError) as exc:
        raise Refused(f'La cinemática inversa no pudo evaluar la pose: {exc}') from exc
    rows = []
    for decision in decisions:
        candidate = decision.candidate
        angles = candidate.q if candidate.q is not None else candidate.q_raw
        q = None if angles is None else [float(v) for v in np.rad2deg(angles)]
        usable, status = False, decision.status
        if decision.admissible:
            try:
                clean_target(q)
                usable = True
                if decision.rank is None:
                    status = 'viable, menor preferencia: ' + status.removeprefix('descartada: ')
            except Refused as exc:
                status = f'fuera de los límites efectivos: {exc}'
        rows.append({'rama': candidate.branch, 'brazo': candidate.arm, 'codo': candidate.elbow,
                     'muneca': candidate.wrist, 'q': q, 'estado': status, 'puesto': decision.rank,
                     'usable': usable, 'costo': decision.weighted_cost if usable else None,
                     'cambio_max': None if q is None else max(abs(a - b) for a, b in zip(q, reference_deg))})
    usable = [row for row in rows if row['usable']]
    ranked = sorted((row for row in usable if row['puesto'] is not None), key=lambda row: row['puesto'])
    chosen = (ranked or sorted(usable, key=lambda row: row['costo']) or [None])[0]
    verdict = report.verdict
    if report.reachable and chosen is None:
        verdict = 'Sin solución utilizable dentro de los límites de envío de esta celda.'
    return {'veredicto': verdict, 'ramas': rows, 'elegida': None if chosen is None else chosen['rama'],
            'pose': list(pose), 'herramienta': tool}
