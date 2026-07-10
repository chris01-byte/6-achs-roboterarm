"""
Kollisionserkennung für den 6-Achs-Roboterarm.

Prüft ob eine gegebene Gelenkstellung zu Selbstkollisionen führt.
Jedes Armsegment wird als Zylinder/Kapsel modelliert. Die Prüfung
berechnet den minimalen Abstand zwischen nicht-benachbarten Segmenten.

Prinzip:
    - Vorwärtskinematik berechnet die 3D-Positionen aller Gelenke
    - Jedes Segment = Linie zwischen zwei Gelenkpunkten
    - Mindestabstand zwischen nicht-benachbarten Segmenten wird geprüft
    - Zusätzlich: Abstand zur Basis (Boden/Plattform)

Verwendung:
    from collision import CollisionChecker
    
    checker = CollisionChecker()
    safe, info = checker.check_configuration([0, -30, 45, 0, 0, 0])
    if not safe:
        print(f"Kollision: {info}")
"""

import numpy as np
from typing import Tuple, List, Optional

from config import (
    COLLISION_MIN_HEIGHT,
    COLLISION_SAFETY_MARGIN,
    COLLISION_SEGMENT_RADII,
    DH_PARAMS,
)
from kinematics import dh_matrix


# =============================================================================
# Geometrische Parameter der Armsegmente
# =============================================================================

# Zusätzliche, bewusst freigegebene Paare. Direkt benachbarte physische
# Segmente werden automatisch übersprungen; weitere Paare nur nach einer
# belastbaren mechanischen Analyse hier eintragen.
SKIP_PAIRS = set()


class CollisionChecker:
    """
    Prüft Gelenkstellungen auf Selbstkollision.
    
    Modelliert den Arm als Kette von Liniensegmenten mit Radius (Kapseln).
    Berechnet den minimalen Abstand zwischen nicht-benachbarten Segmenten.
    
    Attributes:
        segment_radii: Radius jedes Segments in Metern
        safety_margin: Zusätzlicher Sicherheitsabstand
        min_height: Minimale erlaubte Höhe über Basis
    """

    def __init__(
        self,
        segment_radii: List[float] = None,
        safety_margin: float = COLLISION_SAFETY_MARGIN,
        min_height: float = COLLISION_MIN_HEIGHT,
    ):
        self.segment_radii = list(
            COLLISION_SEGMENT_RADII if segment_radii is None else segment_radii
        )
        if len(self.segment_radii) != len(DH_PARAMS):
            raise ValueError("Für jedes DH-Segment wird genau ein Radius benötigt.")
        if any(radius < 0 for radius in self.segment_radii):
            raise ValueError("Segmentradien dürfen nicht negativ sein.")
        if safety_margin < 0 or min_height < 0:
            raise ValueError("Sicherheitsabstand und Mindesthöhe dürfen nicht negativ sein.")
        self.safety_margin = safety_margin
        self.min_height = min_height

    @staticmethod
    def _active_segments(positions: List[np.ndarray]):
        """Liefert nur Segmente mit realer Länge.

        DH-Modelle enthalten oft reine Rotationsgelenke mit identischer
        Position vor und nach der Transformation. Diese Nullsegmente haben
        keine physische Ausdehnung und dürfen keine Selbstkollision erzeugen.
        """
        return [
            (i, positions[i], positions[i + 1])
            for i in range(len(positions) - 1)
            if np.linalg.norm(positions[i + 1] - positions[i]) > 1e-10
        ]

    def get_joint_positions(self, joint_angles_rad: np.ndarray) -> List[np.ndarray]:
        """
        Berechnet die 3D-Positionen aller Gelenkpunkte (0=Basis bis 6=TCP).
        
        Args:
            joint_angles_rad: 6 Gelenkwinkel in Radiant
            
        Returns:
            Liste mit 7 Positionen [Basis, J1, J2, J3, J4, J5, TCP]
        """
        positions = [np.array([0.0, 0.0, 0.0])]  # Basis-Ursprung
        T = np.eye(4)
        
        for i in range(6):
            a, alpha, d, offset = DH_PARAMS[i]
            theta = joint_angles_rad[i] + offset
            T = T @ dh_matrix(a, alpha, d, theta)
            positions.append(T[:3, 3].copy())
        
        return positions

    def segment_distance(
        self, p1: np.ndarray, p2: np.ndarray,
        p3: np.ndarray, p4: np.ndarray
    ) -> float:
        """
        Berechnet den minimalen Abstand zwischen zwei Liniensegmenten.
        
        Segment A: von p1 nach p2
        Segment B: von p3 nach p4
        
        Verwendet die analytische Lösung für den kürzesten Abstand
        zwischen zwei Liniensegmenten im 3D-Raum.
        
        Returns:
            Minimaler Abstand in Metern
        """
        d1 = p2 - p1  # Richtung Segment A
        d2 = p4 - p3  # Richtung Segment B
        r = p1 - p3

        a = np.dot(d1, d1)  # |d1|²
        e = np.dot(d2, d2)  # |d2|²
        f = np.dot(d2, r)

        # Degenerierte Fälle (Segment hat Länge 0)
        if a < 1e-10 and e < 1e-10:
            return np.linalg.norm(r)
        if a < 1e-10:
            t = np.clip(f / e, 0.0, 1.0)
            return np.linalg.norm(r - t * d2)
        
        c = np.dot(d1, r)
        if e < 1e-10:
            s = np.clip(-c / a, 0.0, 1.0)
            return np.linalg.norm(r + s * d1)

        b = np.dot(d1, d2)
        denom = a * e - b * b  # Immer >= 0

        # Nicht-parallele Segmente
        if denom > 1e-10:
            s = np.clip((b * f - c * e) / denom, 0.0, 1.0)
        else:
            s = 0.0

        t = (b * s + f) / e
        
        if t < 0.0:
            t = 0.0
            s = np.clip(-c / a, 0.0, 1.0)
        elif t > 1.0:
            t = 1.0
            s = np.clip((b - c) / a, 0.0, 1.0)

        closest_a = p1 + s * d1
        closest_b = p3 + t * d2
        return np.linalg.norm(closest_a - closest_b)

    def check_configuration(
        self, joint_angles_deg: List[float]
    ) -> Tuple[bool, Optional[str]]:
        """
        Prüft ob eine Gelenkstellung kollisionsfrei ist.
        
        Args:
            joint_angles_deg: 6 Gelenkwinkel in Grad
            
        Returns:
            Tuple (ist_sicher, fehlermeldung)
            - (True, None) wenn kollisionsfrei
            - (False, "Beschreibung") wenn Kollision erkannt
        """
        angles_rad = np.array(joint_angles_deg) * np.pi / 180.0
        positions = self.get_joint_positions(angles_rad)

        # 1. Höhenprüfung: Kein Gelenkpunkt darf die Mindesthöhe unterschreiten.
        for i, pos in enumerate(positions[1:], start=1):
            if pos[2] < self.min_height:
                return False, (
                    f"Gelenkpunkt {i} unter Basisniveau "
                    f"(z={pos[2]*1000:.1f} mm < {self.min_height*1000:.0f} mm)"
                )

        # 2. Segment-Kollisionsprüfung
        segments = self._active_segments(positions)
        for segment_index, (i, p1, p2) in enumerate(segments):
            for other_index, (j, p3, p4) in enumerate(
                segments[segment_index + 1:], start=segment_index + 1
            ):
                # Benachbarte Segmente überspringen
                if other_index == segment_index + 1 or (i, j) in SKIP_PAIRS:
                    continue

                # Abstand berechnen
                dist = self.segment_distance(p1, p2, p3, p4)

                # Mindestabstand = Summe der Radien + Sicherheitsmargin
                min_dist = (
                    self.segment_radii[i] +
                    self.segment_radii[j] +
                    self.safety_margin
                )

                if dist < min_dist:
                    return False, (
                        f"Kollision zwischen Segment {i} und {j}: "
                        f"Abstand {dist*1000:.1f} mm < "
                        f"Mindestabstand {min_dist*1000:.1f} mm"
                    )

        return True, None

    def check_path(
        self,
        start_deg: List[float],
        end_deg: List[float],
        steps: int = 20,
    ) -> Tuple[bool, Optional[str], float]:
        """
        Prüft einen linearen Pfad im Gelenkraum auf Kollisionen.
        
        Interpoliert zwischen Start und Ziel und prüft jeden Zwischenschritt.
        
        Args:
            start_deg: Startwinkel in Grad (6,)
            end_deg: Zielwinkel in Grad (6,)
            steps: Anzahl Prüfpunkte entlang des Pfads
            
        Returns:
            Tuple (ist_sicher, fehlermeldung, kollisions_parameter)
            - kollisions_parameter: Wert 0.0-1.0 wo die Kollision auftritt
        """
        if not isinstance(steps, int) or steps < 1:
            raise ValueError("steps muss eine ganze Zahl größer oder gleich 1 sein.")

        start = np.array(start_deg, dtype=float)
        end = np.array(end_deg, dtype=float)

        for step in range(steps + 1):
            t = step / steps
            config = start + t * (end - start)
            safe, info = self.check_configuration(config.tolist())
            if not safe:
                return False, f"Kollision bei t={t:.2f}: {info}", t

        return True, None, 1.0

    def get_clearance(self, joint_angles_deg: List[float]) -> float:
        """
        Berechnet den minimalen Abstand (Freiraum) der aktuellen Konfiguration.
        
        Nützlich für Optimierung: Je größer der Freiraum, desto sicherer.
        
        Returns:
            Minimaler Freiraum in Metern (negativ = Kollision)
        """
        angles_rad = np.array(joint_angles_deg) * np.pi / 180.0
        positions = self.get_joint_positions(angles_rad)

        min_clearance = float('inf')
        segments = self._active_segments(positions)

        for segment_index, (i, p1, p2) in enumerate(segments):
            for other_index, (j, p3, p4) in enumerate(
                segments[segment_index + 1:], start=segment_index + 1
            ):
                if other_index == segment_index + 1 or (i, j) in SKIP_PAIRS:
                    continue
                dist = self.segment_distance(p1, p2, p3, p4)
                min_dist = self.segment_radii[i] + self.segment_radii[j] + self.safety_margin
                clearance = dist - min_dist
                min_clearance = min(min_clearance, clearance)

        # Auch Höhe prüfen
        for pos in positions[1:]:
            height_clearance = pos[2] - self.min_height
            min_clearance = min(min_clearance, height_clearance)

        return min_clearance
