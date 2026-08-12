"""
Trajektorienplanung für synchronisierte Roboterbewegungen.

Dieses Modul wird vom RobotController für kartesische Linearfahrten
genutzt: Der TCP soll eine gerade Linie im Raum fahren, dazu werden
viele IK-Zwischenpunkte berechnet und sequentiell angefahren.

Für reine Gelenkraum-Bewegungen (move_joints) wird keine dichte
Trajektorie benötigt, da die ESS17-RS Motoren intern Trapezrampen
fahren und die Synchronisation über proportionale Geschwindigkeiten
erfolgt. Die Rampenzeit wird über calculate_proportional_accel_ms()
an den Weg angepasst.
"""

import numpy as np
from scipy.interpolate import CubicSpline
from typing import List


def cartesian_linear_interpolation(
    pos_start: np.ndarray,
    pos_end: np.ndarray,
    steps: int = 20,
) -> List[np.ndarray]:
    """
    Erzeugt Wegpunkte auf einer Geraden im kartesischen Raum.
    Verwendet Smoothstep (Hermite) für sanften Start/Stopp.

    Args:
        pos_start: [x, y, z] Startposition in Metern
        pos_end: [x, y, z] Zielposition in Metern
        steps: Anzahl Wegpunkte (inkl. Start und Ende)

    Returns:
        Liste von [x, y, z] Positionen. points[0] == Start, points[-1] == Ziel.
    """
    pos_start = np.array(pos_start, dtype=float)
    pos_end = np.array(pos_end, dtype=float)
    waypoints = []
    for i in range(steps):
        t = i / max(steps - 1, 1)
        s = 3 * t**2 - 2 * t**3          # Smoothstep: sanfter Anfang und Ende
        waypoints.append(pos_start + s * (pos_end - pos_start))
    return waypoints


def joint_space_interpolation(
    q_start: np.ndarray,
    q_end: np.ndarray,
    steps: int = 20,
) -> List[np.ndarray]:
    """
    Lineare Interpolation im Gelenkraum mit Smoothstep-Profil.

    Nützlich für die Kollisionsprüfung entlang eines Pfads.

    Args:
        q_start: Start-Gelenkwinkel (6,)
        q_end: Ziel-Gelenkwinkel (6,)
        steps: Anzahl Zwischenpunkte

    Returns:
        Liste von Gelenkwinkel-Arrays
    """
    q_start = np.array(q_start, dtype=float)
    q_end = np.array(q_end, dtype=float)
    waypoints = []
    for i in range(steps):
        t = i / max(steps - 1, 1)
        s = 3 * t**2 - 2 * t**3
        waypoints.append(q_start + s * (q_end - q_start))
    return waypoints


def cubic_spline_through_waypoints(
    waypoints: List[np.ndarray],
    durations: List[float],
    dt: float = 0.05,
) -> np.ndarray:
    """
    Kubische Spline-Trajektorie durch mehrere Gelenkraum-Wegpunkte.
    Geschwindigkeit an Start und Ende ist Null (ruhender Arm).

    Args:
        waypoints: Liste von Gelenkwinkel-Arrays [(6,), (6,), ...]
        durations: Zeiten zwischen den Wegpunkten [t1, t2, ...] in Sekunden
        dt: Zeitauflösung

    Returns:
        Array (N, 6) mit interpolierten Gelenkwinkeln
    """
    waypoints = np.array(waypoints, dtype=float)
    times = np.concatenate([[0], np.cumsum(durations)])
    total_time = times[-1]
    t_eval = np.arange(0, total_time, dt)
    trajectory = np.zeros((len(t_eval), 6))

    for axis in range(6):
        cs = CubicSpline(times, waypoints[:, axis],
                         bc_type=((1, 0.0), (1, 0.0)))  # Null-Geschwindigkeit an Enden
        trajectory[:, axis] = cs(t_eval)

    return trajectory


def estimate_duration(
    delta_deg: float,
    speed_deg_s: float,
    accel_ms: int = 500,
) -> float:
    """
    Schätzt die Dauer einer Einzelachsbewegung (Trapezprofil).

    Berücksichtigt Beschleunigungs- und Verzögerungsphase.

    Args:
        delta_deg: Weg in Grad (absolut)
        speed_deg_s: Maximalgeschwindigkeit in °/s
        accel_ms: Rampenzeit in ms

    Returns:
        Geschätzte Dauer in Sekunden
    """
    if delta_deg < 0.01:
        return 0.0
    accel_s = accel_ms / 1000.0
    # Weg in der Beschleunigungsphase: 0.5 * speed * accel_s
    accel_distance = 0.5 * speed_deg_s * accel_s

    if 2 * accel_distance >= delta_deg:
        # Dreiecksprofil (erreicht nie die volle Geschwindigkeit)
        return 2 * np.sqrt(delta_deg / speed_deg_s * accel_s)
    else:
        # Trapezprofil: Beschleunigung + Konstantfahrt + Verzögerung
        const_distance = delta_deg - 2 * accel_distance
        const_time = const_distance / speed_deg_s
        return 2 * accel_s + const_time


def calculate_proportional_accel_ms(
    delta_deg: float,
    speed_deg_s: float,
    base_accel_ms: int = 500,
    min_accel_ms: int = 100,
    max_accel_ms: int = 2000,
) -> int:
    """
    Berechnet eine zum Weg proportionale Rampenzeit.

    Kurze Wege → kürzere Rampen (sonst dauert alles ewig).
    Lange Wege → längere Rampen (sanfter).

    Args:
        delta_deg: Weg in Grad (absolut)
        speed_deg_s: Geschwindigkeit in °/s
        base_accel_ms: Basiswert für moderate Wege (nicht direkt verwendet,
                       dient als Referenz für die Kalibrierung)
        min_accel_ms: Untergrenze
        max_accel_ms: Obergrenze

    Returns:
        Rampenzeit in Millisekunden (min_accel_ms <= r <= max_accel_ms)
    """
    if delta_deg < 1.0:
        return min_accel_ms

    # Geschätzte Fahrzeit, Rampe ~ 25 % der Gesamtdauer
    duration = delta_deg / speed_deg_s
    accel = int(duration * 1000 * 0.25)
    return max(min_accel_ms, min(accel, max_accel_ms))
