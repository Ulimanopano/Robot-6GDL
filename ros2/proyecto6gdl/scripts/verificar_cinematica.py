#!/usr/bin/env python3
"""Valida que la cinematica directa del URDF coincida con la tabla D-H modificada (Craig).

 1) Calcula T(base_link -> tool0) desde la tabla D-H:  prod_i Rx(alpha) Tx(a) Rz(theta_i+off) Tz(d)
 2) Calcula lo mismo recorriendo las juntas del URDF (xacro expandido) con numpy.
 3) Compara en las poses A, B, C del reporte (Kinematics_Robot6DOF_V13) y en N poses aleatorias.

Uso:  ros2 run proyecto6gdl verificar_cinematica.py      (o python3 verificar_cinematica.py)
"""
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np

try:
    from ament_index_python.packages import get_package_share_directory
    XACRO = get_package_share_directory('proyecto6gdl') + '/urdf/proyecto6gdl.urdf.xacro'
except Exception:  # ejecutado fuera de un workspace sourceado
    import os
    XACRO = os.path.join(os.path.dirname(__file__), '..', 'urdf', 'proyecto6gdl.urdf.xacro')

# ---- tabla D-H modificada (metros, radianes) --------------------------------
D1, A2, D4, D7 = 0.224, 0.160, 0.160, 0.08335
PI2 = np.pi / 2
DH = [  # alpha_{i-1}, a_{i-1}, d_i, offset de theta_i
    (0.0, 0.0, D1, 0.0),
    (PI2, 0.0, 0.0, PI2),
    (0.0, A2, 0.0, -PI2),
    (-PI2, 0.0, D4, 0.0),
    (PI2, 0.0, 0.0, 0.0),
    (-PI2, 0.0, 0.0, 0.0),
]


def rx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1.0]])


def rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])


def tr(x, y, z):
    T = np.eye(4)
    T[:3, 3] = (x, y, z)
    return T


def fk_dh(q):
    T = np.eye(4)
    for (al, a, d, off), qi in zip(DH, q):
        T = T @ rx(al) @ tr(a, 0, 0) @ rz(qi + off) @ tr(0, 0, d)
    return T @ tr(0, 0, D7)


# ---- URDF -------------------------------------------------------------------
def rpy_to_R(r, p, y):
    return (rz(y) @ np.array([[np.cos(p), 0, np.sin(p), 0], [0, 1, 0, 0], [-np.sin(p), 0, np.cos(p), 0], [0, 0, 0, 1]])
            @ rx(r))


def load_urdf():
    xml = subprocess.run(['xacro', XACRO], check=True, capture_output=True, text=True).stdout
    root = ET.fromstring(xml)
    joints = {}
    for j in root.findall('joint'):
        o = j.find('origin')
        xyz = [float(v) for v in o.get('xyz', '0 0 0').split()]
        rpy = [float(v) for v in o.get('rpy', '0 0 0').split()]
        joints[(j.find('parent').get('link'), j.find('child').get('link'))] = (
            j.get('name'), j.get('type'), tr(*xyz) @ rpy_to_R(*rpy))
    return root, joints


def fk_urdf(joints, q):
    chain = [('base_link', 'link_1'), ('link_1', 'link_2'), ('link_2', 'link_3'),
             ('link_3', 'link_4'), ('link_4', 'link_5'), ('link_5', 'link_6'), ('link_6', 'tool0')]
    T, k = np.eye(4), 0
    for key in chain:
        _, typ, To = joints[key]
        T = T @ To
        if typ == 'revolute':
            T = T @ rz(q[k])
            k += 1
    return T


def main(n_random=500):
    root, joints = load_urdf()
    deg = np.deg2rad
    # poses y posiciones de referencia del reporte (mm -> m), ver Tabla "Forward kinematics check"
    casos = {
        'A (0,0,0,0,0,0)': ([0, 0, 0, 0, 0, 0], (0, 0, 0.62735), (0, 0, 1)),
        'B (0,90,0,0,0,0)': ([0, 90, 0, 0, 0, 0], (-0.40335, 0, 0.224), (-1, 0, 0)),
        'C (90,0,90,0,0,0)': ([90, 0, 90, 0, 0, 0], (0, -0.24335, 0.384), (0, -1, 0)),
    }
    ok = True
    print(f'{"caso":20s} {"p URDF [m]":34s} {"p reporte [m]":28s} err_pos[m]  z6 URDF')
    for nombre, (qd, pref, zref) in casos.items():
        q = deg(qd)
        Tu, Td = fk_urdf(joints, q), fk_dh(q)
        e_ref = np.linalg.norm(Tu[:3, 3] - pref)
        e_z = np.linalg.norm(Tu[:3, 2] - zref)
        ok &= e_ref < 1e-9 and e_z < 1e-9 and np.abs(Tu - Td).max() < 1e-9
        print(f'{nombre:20s} {np.array2string(Tu[:3, 3], precision=5, suppress_small=True):34s} '
              f'{str(pref):28s} {e_ref:.1e}   {np.round(Tu[:3, 2], 3)}')
    rng = np.random.default_rng(0)
    emax = 0.0
    for _ in range(n_random):
        q = rng.uniform(-np.pi, np.pi, 6)
        emax = max(emax, np.abs(fk_urdf(joints, q) - fk_dh(q)).max())
    print(f'\nURDF vs tabla D-H, {n_random} poses aleatorias: max |dT| = {emax:.2e}')
    ok &= emax < 1e-9
    print('RESULTADO:', 'OK, el URDF coincide con la tabla D-H' if ok else 'FALLO')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
