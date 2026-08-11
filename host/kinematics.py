"""
Inverse Kinematik für 6-Achsen Roboterarm (ESS17-RS / Modbus RTU).

Verwendet Denavit-Hartenberg Parameter und numerische Lösung.
Die DH-Parameter und Gelenkgrenzen werden aus config.py importiert,
damit alles an einem zentralen Ort konfiguriert wird.
"""

import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

from config import DH_PARAMS, JOINT_LIMITS_RAD as JOINT_LIMITS


def dh_matrix(a, alpha, d, theta):
    """Berechne 4x4 DH-Transformationsmatrix."""
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct, -st*ca,  st*sa, a*ct],
        [st,  ct*ca, -ct*sa, a*st],
        [0,   sa,     ca,    d],
        [0,   0,      0,     1]
    ])


def forward_kinematics(joint_angles):
    """
    Vorwärtskinematik: Berechne Endeffektor-Pose aus Gelenkwinkeln.
    
    Args:
        joint_angles: Array mit 6 Gelenkwinkeln in Radiant
        
    Returns:
        4x4 Transformationsmatrix (Position + Orientierung)
    """
    T = np.eye(4)
    for i in range(6):
        a, alpha, d, offset = DH_PARAMS[i]
        theta = joint_angles[i] + offset
        T = T @ dh_matrix(a, alpha, d, theta)
    return T


def get_position(joint_angles):
    """Gibt XYZ-Position des Endeffektors zurück."""
    T = forward_kinematics(joint_angles)
    return T[:3, 3]


def get_orientation(joint_angles):
    """Gibt Orientierung als Euler-Winkel (XYZ) zurück."""
    T = forward_kinematics(joint_angles)
    return Rotation.from_matrix(T[:3, :3]).as_euler('xyz')


def inverse_kinematics(target_pos, target_orient=None, q_init=None, 
                       pos_weight=1.0, orient_weight=0.5):
    """
    Inverse Kinematik: Finde Gelenkwinkel für gewünschte Endeffektor-Pose.
    Numerische Lösung mittels Optimierung.
    
    Args:
        target_pos: Zielposition [x, y, z] in Metern
        target_orient: Zielorientierung als Euler-Winkel [rx, ry, rz] (optional)
        q_init: Startschätzung für Gelenkwinkel (optional)
        pos_weight: Gewichtung der Position
        orient_weight: Gewichtung der Orientierung
        
    Returns:
        Gelenkwinkel in Radiant oder None wenn keine Lösung
    """
    if q_init is None:
        q_init = np.zeros(6)

    target_pos = np.array(target_pos)

    def cost_function(q):
        T = forward_kinematics(q)
        pos_error = np.linalg.norm(T[:3, 3] - target_pos)
        cost = pos_weight * pos_error**2

        if target_orient is not None:
            orient = Rotation.from_matrix(T[:3, :3]).as_euler('xyz')
            orient_error = np.linalg.norm(orient - np.array(target_orient))
            cost += orient_weight * orient_error**2

        return cost

    # Optimierung mit Gelenkgrenzen
    bounds = [(JOINT_LIMITS[i, 0], JOINT_LIMITS[i, 1]) for i in range(6)]
    
    result = minimize(cost_function, q_init, method='L-BFGS-B',
                      bounds=bounds, options={'maxiter': 500, 'ftol': 1e-10})

    if result.fun < 1e-4:  # Toleranz: < 0.01m Fehler
        return result.x
    
    # Zweiter Versuch mit zufälligem Startpunkt
    for _ in range(10):
        q_rand = np.random.uniform(JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])
        result = minimize(cost_function, q_rand, method='L-BFGS-B',
                          bounds=bounds, options={'maxiter': 500, 'ftol': 1e-10})
        if result.fun < 1e-4:
            return result.x

    return None  # Keine Lösung gefunden


def jacobian(joint_angles, delta=1e-6):
    """Berechne numerischen Jacobian."""
    J = np.zeros((6, 6))
    pos0 = get_position(joint_angles)
    orient0 = get_orientation(joint_angles)
    
    for i in range(6):
        q_plus = joint_angles.copy()
        q_plus[i] += delta
        pos_plus = get_position(q_plus)
        orient_plus = get_orientation(q_plus)
        
        J[:3, i] = (pos_plus - pos0) / delta
        J[3:, i] = (orient_plus - orient0) / delta
    
    return J
