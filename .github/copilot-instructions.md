# Roboterarm - 6-Achsen Steuerung (ESS17-RS / Modbus RTU)

## Projektübersicht
- 6-Achsen Roboterarm mit ESS17-RS Closed-Loop-Schrittmotoren
- NVIDIA Jetson als zentrale Steuerung (Bildverarbeitung, IK, Modbus-Master)
- RS485/Modbus RTU Kommunikation (kein Teensy, kein STEP/DIR)
- Python Host-Anwendung mit Tkinter-GUI

## Projektstruktur
- `host/` - Python Steuerungsanwendung
  - `config.py` - Zentrale Konfiguration (Register, Getriebe, Limits)
  - `modbus_comm.py` - RS485/Modbus RTU Low-Level-Kommunikation (pymodbus)
  - `motor.py` - ESS17-RS Motor-Abstraktion (Positions-/Geschwindigkeitsfahrt, Homing)
  - `robot_controller.py` - 6-Achs-Koordination, Watchdog, IK-Integration
  - `kinematics.py` - Vorwärts-/Inverse Kinematik (DH-Parameter)
  - `trajectory.py` - Trajektorienplanung
  - `gui.py` - Tkinter-GUI (Hauptprogramm)

## Technologie-Stack
- **Host**: Python 3.10+ / pymodbus / NumPy / SciPy / Tkinter
- **Kommunikation**: RS485 / Modbus RTU über isolierten USB-RS485-Adapter
- **Motoren**: ESS17-RS (integrierter Treiber, Closed-Loop, Trapezrampen)

## Entwicklungsrichtlinien
- Keine Firmware nötig – Motoren werden direkt über Modbus-Register gesteuert
- Alle Winkel in Grad für Benutzerinteraktion, Radiant intern in Kinematik
- Getriebe-Übersetzung und Pulse/Grad in config.py konfiguriert
- Modbus-Register-Adressen als benannte Konstanten in config.py (Klasse REG)
- Sicherheit: Hardware-Not-Aus ist Pflicht, Software-Stop ist kein Personenschutz
