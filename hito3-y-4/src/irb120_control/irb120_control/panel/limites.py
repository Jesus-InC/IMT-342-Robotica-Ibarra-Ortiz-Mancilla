"""Límites articulares del panel: los del IRB 120 con el margen de 2° que también aplica el RAPID."""
import math
import xml.etree.ElementTree as ET

from irb120_conexion.rutas import PROJECT

from irb120_control.rws_j6 import LIMITS, Refused
from irb120_control.rws_mover import MARGIN_DEG

def limites_urdf(path):
    """Intersección en grados de límites RAPID y límites de posición del URDF real."""
    try:
        root = ET.parse(path).getroot()
        result = []
        for i, (rapid_lo, rapid_hi) in enumerate(LIMITS, 1):
            name = f'joint_{i}'
            joints = [j for j in root.findall('joint') if j.get('name') == name]
            if len(joints) != 1 or joints[0].get('type') != 'revolute':
                raise ValueError(f'{name}: falta o está duplicado')
            limit = joints[0].find('limit')
            if limit is None:
                raise ValueError(f'{name}: falta limit')
            lo, hi = float(limit.attrib['lower']), float(limit.attrib['upper'])
            if not math.isfinite(lo) or not math.isfinite(hi) or lo >= hi:
                raise ValueError(f'{name}: límites inválidos')
            for control_joint in root.findall(f"ros2_control/joint[@name='{name}']"):
                interfaces = control_joint.findall("command_interface[@name='position']")
                if len(interfaces) > 1:
                    raise ValueError(f'{name}: interfaces de posición duplicadas')
                for interface in interfaces:
                    for param in interface.findall('param'):
                        key = param.get('name')
                        if key not in ('min', 'max'):
                            continue
                        val = float(param.text)
                        if not math.isfinite(val):
                            raise ValueError(f'{name}: límite no finito')
                        if key == 'min': lo = max(lo, val)
                        else: hi = min(hi, val)
            low = max(rapid_lo + MARGIN_DEG, math.degrees(lo))
            high = min(rapid_hi - MARGIN_DEG, math.degrees(hi))
            if not math.isfinite(low) or not math.isfinite(high) or low >= high:
                raise ValueError(f'{name}: intersección vacía')
            result.append((low, high))
        return result
    except (OSError, ET.ParseError, KeyError, TypeError, ValueError) as exc:
        raise Refused(f'No se pueden verificar los límites del URDF real: {exc}') from exc


if PROJECT is None:
    raise Refused('No se encontró el proyecto para cargar los límites del URDF real.')
BOUNDS = limites_urdf(PROJECT / 'config_irb120_real/irb120_real.urdf')
EXT = [9e9] * 6           # ejes externos «sin usar» en un jointtarget


def clean_target(values):
    """Seis ángulos finitos en grados dentro de los límites con margen; si no, Refused."""
    if not isinstance(values, (list, tuple)) or len(values) != 6:
        raise Refused('Se esperan exactamente seis ángulos (J1..J6) en grados.')
    result = []
    for index, (value, (lo, hi)) in enumerate(zip(values, BOUNDS), start=1):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise Refused(f'J{index} no es un número válido.')
        if not lo <= value <= hi:
            raise Refused(f'J{index}={value:.3f}° fuera de [{lo:g}, {hi:g}]°.')
        result.append(float(value))
    return result
