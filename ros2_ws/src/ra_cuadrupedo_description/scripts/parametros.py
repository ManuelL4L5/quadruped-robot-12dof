"""Lee config/robot.yaml, la unica fuente de medidas, posturas y limites del robot.

Lo usan los demas scripts. Busca el archivo en el paquete instalado y, si no esta instalado, en
../config/robot.yaml junto a este archivo. Devuelve None si no lo encuentra.
"""
import os

import yaml


def ruta_yaml():
    try:
        from ament_index_python.packages import get_package_share_directory
        r = os.path.join(get_package_share_directory('ra_cuadrupedo_description'), 'config', 'robot.yaml')
        if os.path.isfile(r):
            return r
    except Exception:
        pass
    r = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'robot.yaml')
    return r if os.path.isfile(r) else None


def cargar():
    r = ruta_yaml()
    if r is None:
        return None
    with open(r, encoding='utf-8') as f:
        return yaml.safe_load(f)
