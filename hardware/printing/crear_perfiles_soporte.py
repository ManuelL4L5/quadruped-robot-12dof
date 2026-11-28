# -*- coding: utf-8 -*-
"""Crea en Creality Print 6 dos perfiles de proceso para que la cara sobre soportes salga limpia.

Parten de «ultima_version_old» (el perfil que se usa con la Ender-3 V3 Plus) y solo cambian la
interfaz de soporte:
  - distancia Z superior 0,25 → 0,20 mm (una capa justa: la cara no se cuelga en el hueco);
  - capas de interfaz superiores 2 → 3;
  - espaciado de la interfaz 0,5 → 0,2 mm (techo casi macizo, sin surcos entre líneas);
  - patrón de interfaz: rectilíneo;
  - velocidad de interfaz 80 → 50 mm/s y de soporte 150 → 100 mm/s.
Uno usa soportes de árbol (como ahora) y el otro normales, para comparar con prueba_soportes.stl.
Creality Print los ve al volver a abrirlo.
"""
import json
import os
import time

CARPETA = os.path.join(os.environ['APPDATA'], 'Creality', 'Creality Print', '6.0', 'user', 'default', 'process')
COMUNES = {
    # lo que ya tenía «ultima_version_old»
    'base_id': 'GP004',
    'brim_type': 'inner_only',
    'elefant_foot_compensation': '0.2',
    'elefant_foot_compensation_layers': '2',
    'enable_support': '1',
    'from': 'User',
    'inherits': '0.20mm Standard @Creality Ender-3 V3 Plus 0.4 nozzle',
    'initial_layer_print_height': '0.25',
    'inner_wall_speed': '200',
    'is_custom_defined': '0',
    'outer_wall_speed': '100',
    'seam_position': 'nearest',
    'sparse_infill_pattern': 'honeycomb',
    'version': '25.8.30.15',
    # interfaz de soporte
    'support_top_z_distance': '0.2',
    'support_interface_top_layers': '3',
    'support_interface_spacing': '0.2',
    'support_interface_pattern': 'rectilinear',
    'support_interface_speed': '50',
    'support_speed': '100',
}
PERFILES = {
    'soportes_limpios_arbol': {'support_type': 'tree(auto)'},
    'soportes_limpios_normal': {'support_type': 'normal(auto)'},
}

for nombre, propios in PERFILES.items():
    datos = dict(COMUNES, **propios, name=nombre, print_settings_id=nombre)
    ruta = os.path.join(CARPETA, nombre + '.json')
    with open(ruta, 'w', encoding='utf-8') as f:
        json.dump(dict(sorted(datos.items())), f, indent=4, ensure_ascii=False)
    with open(os.path.join(CARPETA, nombre + '.info'), 'w', encoding='utf-8') as f:
        f.write(f'sync_info = create\nuser_id = \nsetting_id = \nbase_id = GP004\nupdated_time = {int(time.time())}\n')
    print('creado:', ruta)
