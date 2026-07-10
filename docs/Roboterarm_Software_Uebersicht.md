# Roboterarm – Software-Übersicht & Dokumentation

**6-Achs-Roboterarm – ESS17-RS / Modbus RTU / NVIDIA Jetson**  
Stand: 28.05.2026

---

## 1. Projektüberblick

| Eigenschaft | Beschreibung |
|---|---|
| **Ziel** | Mobiler Pick-and-Place-Roboter mit 6-Achs-Arm |
| **Steuerung** | NVIDIA Jetson (Bildverarbeitung, IK, Modbus-Master) |
| **Antriebe** | 6 × ESS17-RS Closed-Loop-Schrittmotoren |
| **Kommunikation** | RS485 / Modbus RTU (Halbduplex, Daisy-Chain, 115200 Baud) |
| **Software** | Python 3.10+ mit pymodbus, NumPy, SciPy, Tkinter |
| **Besonderheit** | Kein Teensy, kein STEP/DIR – direkte Modbus-Register-Steuerung |

---

## 2. Systemarchitektur

```
┌─────────────────────────────────────────────────────────────────┐
│  NVIDIA Jetson                                                   │
│  ┌──────────────────────────────────────────────────────────┐   │
│  │  Python-Anwendung                                         │   │
│  │  gui.py → robot_controller.py → motor.py → modbus_comm.py│   │
│  └──────────────────────────────────────────────────────────┘   │
└─────────────────────┬───────────────────────────────────────────┘
                      │ USB (galvanisch isoliert)
                      │
              ┌───────┴────────┐
              │ USB-RS485-Adapter│
              └───────┬────────┘
                      │
    ┌─────────────────┼── RS485-Bus (A+ / B- / RGND) ─────────────┐
    │         │       │         │         │         │              │
  ┌─┴─┐   ┌──┴─┐  ┌──┴─┐   ┌──┴─┐   ┌──┴─┐   ┌──┴─┐          │
  │J1 │   │J2  │  │J3  │   │J4  │   │J5  │   │J6  │       120 Ω│
  │Adr1│   │Adr2│  │Adr3│   │Adr4│   │Adr5│   │Adr6│          │
  │Basis│  │Schul│ │Ellb│   │H.Rot│  │H.Kip│  │Flan│          │
  └────┘   └────┘  └────┘   └────┘   └────┘   └────┘          │
                                                                  │
    └─────────────────────────────────────────────────────────────┘
```

---

## 3. Software-Schichten

```
┌──────────────────────────────────────────────────┐
│  gui.py                  Benutzeroberfläche       │  ← Tkinter
├──────────────────────────────────────────────────┤
│  robot_controller.py     6-Achs-Koordination     │  ← Watchdog, IK
├──────────────────────────────────────────────────┤
│  collision.py            Kollisionsvermeidung     │  ← Kapsel-Modell
├──────────────────────────────────────────────────┤
│  motor.py                Einzelachsen-Steuerung   │  ← Position, Homing
├──────────────────────────────────────────────────┤
│  modbus_comm.py          Register lesen/schreiben │  ← pymodbus
├──────────────────────────────────────────────────┤
│  config.py               Hardware-Konfiguration   │  ← Register, Getriebe
└──────────────────────────────────────────────────┘
```

---

## 4. Dateiübersicht & Zweck

### `host/config.py` – Zentrale Konfiguration

**Zweck:** EINZIGER Ort für alle Hardware-abhängigen Parameter.

| Inhalt | Beschreibung |
|---|---|
| `SERIAL_PORT`, `BAUDRATE` | RS485-Verbindungsparameter |
| `JOINT_ADDRESSES` | Modbus-Adressen der 6 Motoren (1–6) |
| Klasse `REG` | Alle Modbus-Register als benannte Konstanten |
| Klasse `CTRL` | Bit-Masken für Steuerregister 0x0027 |
| `ALARM_CODES` | Fehlercode → Klartext-Zuordnung |
| `GEAR_RATIOS` | Getriebeübersetzung pro Achse (z.B. 50:1, 100:1) |
| `MOTOR_ENCODER_PPR` | Encoderauflösung des ESS-RS (1000 PPR) |
| `MOTOR_POSITION_UNITS_PER_REV` | Im Treiber konfigurierte Modbus-Positionsauflösung |
| `angle_to_pulses()` | Grad → Motorpulse (inkl. Getriebe) |
| `pulses_to_angle()` | Motorpulse → Grad |
| `JOINT_LIMITS_DEG` | Softwaregrenzen ±150° pro Achse |
| `DH_PARAMS` | Denavit-Hartenberg Parameter für Kinematik |
| `DEFAULT_SPEED_RPM` | Standard-Geschwindigkeit (60 rpm) |
| `TEST_MAX_SPEED_RPM` | Testmodus-Limit (30 rpm) |
| `WATCHDOG_INTERVAL_S` | Statusabfrage alle 0.5 s |

---

### `host/modbus_comm.py` – Modbus-Kommunikation

**Zweck:** Kapselt die gesamte RS485/Modbus-RTU-Kommunikation.

| Methode | Funktion |
|---|---|
| `connect(port)` | RS485-Port öffnen |
| `disconnect()` | Port freigeben |
| `read_register(slave, addr)` | Ein 16-Bit Register lesen (FC03) |
| `read_registers(slave, addr, count)` | Mehrere Register lesen |
| `write_register(slave, addr, value)` | Ein Register schreiben (FC06) |
| `write_registers(slave, addr, values)` | Mehrere Register schreiben (FC16) |
| `read_32bit(slave, addr)` | 32-Bit Wert aus 2 Registern (signed) |
| `write_32bit(slave, addr, value)` | 32-Bit Wert in 2 Register |
| `ping(slave_id)` | Motor erreichbar? |
| `scan_bus()` | Adressen 1–6 durchprobieren |

**Besonderheiten:**
- Thread-sicher (Lock) – Modbus RTU ist Halbduplex
- Retry-Logik (3 Versuche pro Transaktion)
- Timeout-Handling

---

### `host/motor.py` – ESS17-RS Motor-Abstraktion

**Zweck:** Repräsentiert einen einzelnen Motor. Eine Instanz pro Achse.

| Methode | Funktion |
|---|---|
| `enable()` | Motor bestromt (hält Position) |
| `disable()` | Motor stromlos (dreht frei) |
| `move_to_position(deg, ...)` | Positionsfahrt mit Trapezrampe |
| `start_velocity(rpm)` | Kontinuierliche Drehung (Jog) |
| `stop()` | Normaler Stop mit Bremsrampe |
| `emergency_stop()` | Sofort-Stop ohne Rampe |
| `home(mode, ...)` | Referenzfahrt (Home-Sensor) |
| `get_status()` | Position, Geschwindigkeit, Alarm lesen |
| `get_position_deg()` | Aktuelle Position in Grad |
| `has_alarm()` | Alarm aktiv? |
| `clear_alarm()` | Alarm rücksetzen |
| `save_parameters()` | Parameter in EEPROM speichern |

**Ablauf einer Positionsfahrt:**
1. Rampenparameter schreiben (Reg 0x0021/22)
2. Geschwindigkeit schreiben (Reg 0x0023)
3. Zielposition schreiben (Reg 0x0024/25, 32-Bit)
4. Steuerregister: Start-Bit setzen (Reg 0x0027)
5. Motor fährt intern Trapezrampe
6. Optional: Warten bis Geschwindigkeit = 0

---

### `host/collision.py` – Selbstkollisionserkennung

**Zweck:** Verhindert dass Armsegmente sich gegenseitig blockieren oder kollidieren.

| Methode | Funktion |
|---|---|
| `check_configuration(angles_deg)` | Prüft ob Stellung kollisionsfrei |
| `check_path(start, end, steps)` | Prüft linearen Pfad (20 Zwischenpunkte) |
| `get_clearance(angles_deg)` | Minimaler Freiraum in Metern |
| `get_joint_positions(angles_rad)` | 3D-Positionen aller Gelenke |
| `segment_distance(p1,p2,p3,p4)` | Abstand zwischen 2 Liniensegmenten |

**Funktionsprinzip:**
1. Vorwärtskinematik → 3D-Positionen aller 7 Gelenkpunkte
2. Jedes Segment = Linie mit Radius (Kapsel-Modell)
3. Für nicht-benachbarte Paare: minimaler Abstand berechnen
4. Wenn Abstand < (Radius_A + Radius_B + 10mm): **KOLLISION**
5. Zusätzlich: Kein Punkt darf unter Basisebene sinken

**Parameter:**
- `collision.segment_radii`: Kapseldicke pro Segment (in `robot_config.yaml`)
- `collision.safety_margin`: zusätzlicher Abstand
- `collision.min_height`: Mindesthöhe über Plattform

---

### `host/robot_controller.py` – Zentrale Steuerung

**Zweck:** Koordiniert alle 6 Motoren und integriert alle Subsysteme.

| Methode | Funktion |
|---|---|
| `connect(port)` | Bus verbinden, Motoren scannen, Watchdog starten |
| `disconnect()` | Stop, Watchdog beenden, Port freigeben |
| `enable_all()` / `disable_all()` | Alle Motoren ein/aus |
| `home_all(sequential=True)` | Referenzfahrt (empf.: sequentiell) |
| `move_joints(angles_deg)` | **6 Winkel in Grad anfahren** |
| `move_joint(idx, deg)` | Einzelachse bewegen |
| `move_to_xyz(x, y, z)` | Kartesisch (IK intern) |
| `emergency_stop_all()` | Software-Notaus alle Achsen |
| `get_all_status()` | Status aller 6 Motoren |
| `get_joint_positions_deg()` | Aktuelle 6 Gelenkwinkel |

**Automatische Sicherheitsprüfungen vor jeder Bewegung:**
1. ✅ Roboter referenziert?
2. ✅ Zielkonfiguration kollisionsfrei? (collision.py)
3. ✅ Pfad kollisionsfrei? (collision.py)
4. ✅ Softwarelimit pro Achse? (motor.py)
5. ✅ Kein Alarm aktiv? (motor.py)

**Watchdog-Thread:**
- Fragt alle 500 ms Status aller Motoren ab
- Erkennt Alarme und meldet sie an GUI
- Erkennt Verbindungsverlust (5 Fehler in Folge)

---

### `host/kinematics.py` – Kinematik

**Zweck:** Berechnet Gelenkwinkel ↔ Endeffektorposition.

| Funktion | Beschreibung |
|---|---|
| `forward_kinematics(q)` | 6 Winkel → 4×4 Transformationsmatrix |
| `get_position(q)` | 6 Winkel → [x, y, z] in Metern |
| `get_orientation(q)` | 6 Winkel → Euler-Winkel [rx, ry, rz] |
| `inverse_kinematics(pos, orient)` | [x,y,z] → 6 Winkel (numerisch) |
| `jacobian(q)` | Numerischer 6×6 Jacobian |

DH-Parameter und Gelenkgrenzen kommen aus `config.py`.

---

### `host/trajectory.py` – Trajektorienplanung

**Zweck:** Erzeugt sanfte Bewegungsprofile (derzeit optional, da Motoren intern Rampen fahren).

| Funktion | Beschreibung |
|---|---|
| `linear_trajectory()` | Lineare Interpolation im Gelenkraum |
| `trapezoidal_trajectory()` | Trapezförmiges Geschwindigkeitsprofil |
| `cubic_spline_trajectory()` | Kubische Splines durch Wegpunkte |
| `cartesian_linear_trajectory()` | Kartesische Linearinterpolation |

---

### `host/gui.py` – Benutzeroberfläche

**Zweck:** Tkinter-GUI zur manuellen Steuerung und Überwachung.

| Bereich | Funktion |
|---|---|
| RS485-Verbindung | Port eingeben, Verbinden/Trennen, Bus scannen |
| Homing | Referenzfahrt aller Achsen oder einzeln (J1–J6) |
| Gelenksteuerung | 6 Schieberegler (±150°), "Fahre alle Gelenke" |
| Kartesisch | X/Y/Z in Metern → IK berechnet Winkel |
| Einstellungen | Geschwindigkeit (10–100%), Testmodus an/aus |
| Live-Status | Tabelle: Position, Geschwindigkeit, Alarm pro Motor |
| NOTAUS | Großer roter Button → Emergency Stop an alle |

---

## 5. Modbus-Register Kurzreferenz

| Register | Lesen/Schreiben | Funktion |
|---|---|---|
| 0x0006 | R | Fehlercode (0=OK, 0x01=Überstrom, 0x02=Überspg, 0x03=Unterspg, 0x05=Out of tolerance) |
| 0x0007 | R | Bewegungsstatus |
| 0x000A/0B | R | Istposition High/Low (32-Bit signed) |
| 0x000C | R | Istgeschwindigkeit (r/min) |
| 0x001D | W | Jog-Geschwindigkeit |
| 0x001E/1F | W | Jog-Beschleunigung/Verzögerung (ms) |
| 0x0021 | W | Beschleunigungszeit (ms) |
| 0x0022 | W | Verzögerungszeit (ms) |
| 0x0023 | W | Positioniergeschwindigkeit (r/min) |
| 0x0024/25 | W | Zielposition High/Low (32-Bit) |
| **0x0027** | **W** | **Steuerregister** (siehe unten) |
| 0x002D | W | Sonderbefehle (0x11=Release, 0x12=Enable, 0x21=AlarmClear, 0x31=PosReset, 0x42=Save) |
| 0x0031 | W | Homing-Modus |
| 0x0032 | W | Homing-Geschwindigkeit |
| 0x0033 | W | Homing-Rückfahrgeschwindigkeit |

### Steuerregister 0x0027 (Bit-Bedeutung)

| Bit | Wert | Funktion |
|---|---|---|
| 0 | 0x0001 | Positionsbewegung starten |
| 1 | 0x0002 | Geschwindigkeitsbewegung starten |
| 2 | 0x0004 | 0=Absolut, 1=Relativ |
| 3 | 0x0008 | 0=Ignorieren wenn läuft, 1=Sofort unterbrechen |
| 4 | 0x0010 | Homing starten |
| 8 | 0x0100 | Normaler Stop (mit Bremsrampe) |
| 9 | 0x0200 | Emergency Stop (ohne Rampe) |

---

## 6. Sicherheitskonzept

### Software-Schutzmaßnahmen

| Maßnahme | Implementiert in |
|---|---|
| Softwarelimits ±150° | motor.py + config.py |
| Warnung ab ±155° | motor.py |
| Kollisionsprüfung (Ziel + Pfad) | collision.py, robot_controller.py |
| Watchdog (500 ms Zyklus) | robot_controller.py |
| Alarm-Erkennung & Abbruch | motor.py, robot_controller.py |
| Testmodus (30 rpm max) | robot_controller.py, config.py |
| Software Emergency-Stop | motor.py (Bit 9) |
| Verbindungsverlust-Erkennung | robot_controller.py (Watchdog) |

### ⚠ Hardware-Sicherheit (PFLICHT, nicht in Software!)

- **Hardware-Not-Aus** – unterbricht 24V physisch
- **Mechanische Endanschläge** – ±165° bis ±170°
- **Sicherung pro Achse** – gegen Kurzschluss
- **Bremse an J2/J3** – gegen Absacken bei Stromausfall

---

## 7. Inbetriebnahme-Phasen

| Phase | Beschreibung |
|---|---|
| **0: Vorbereitung** | Getriebe auslegen, Netzteil dimensionieren, Adapter wählen |
| **1: Ein-Achsen-Test** | 1 Motor am Tisch, Register lesen/schreiben, kleine Bewegung |
| **2: Bus-Test** | Alle 6 Motoren mit Adressen 1–6, Bus-Scan, Statusabfrage |
| **3: Mechanik** | Gelenke montieren, Homing-Sensoren, Endanschläge, Kabeltest |
| **4: Gesamtbewegung** | IK ohne Last, Greifer, Kamera schrittweise integrieren |

---

## 8. Anpassung an eigene Hardware

In `host/robot_config.yaml` anpassen:

| Parameter | Beispiel | Bedeutung |
|---|---|---|
| `serial.port` | `/dev/ttyUSB0` | RS485-Port |
| `joints[].gear_ratio` | `50.0` | Übersetzung pro Achse |
| `motor.encoder_ppr` | `1000` | Encoderauflösung laut ESS-RS Datenblatt |
| `motor.position_units_per_rev` | `3200` | Im Treiber konfigurierte Positionsauflösung; einmessen |
| `dh_parameters` | `[[a, α, d, θ], ...]` | Armgeometrie (Meter, Radiant) |
| `joints[].limit_neg/pos` | `[-150,150]` | Gelenkgrenzen |

In `host/robot_config.yaml` anpassen:

| Parameter | Bedeutung |
|---|---|
| `collision.segment_radii` | Dicke jedes Armsegments (Meter) |
| `collision.safety_margin` | Extra-Sicherheitsabstand |

---

## 9. Abhängigkeiten

```
numpy>=1.24       # Matrizenrechnung, Kinematik
scipy>=1.10       # Optimierung (IK), Splines
pymodbus>=3.6     # Modbus RTU Kommunikation
```

Installation: `pip install -r host/requirements.txt`

---

*Diese Datei als PDF exportieren: In VS Code → Ctrl+Shift+P → "Markdown: Print to PDF" (erfordert Extension "Markdown PDF") oder über einen beliebigen Markdown→PDF-Konverter.*
