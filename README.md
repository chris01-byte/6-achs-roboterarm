# 6-Achs-Roboterarm – ESS17-RS / Modbus RTU / NVIDIA Jetson

## Inhaltsverzeichnis

1. [Projektübersicht](#projektübersicht)
2. [Systemarchitektur](#systemarchitektur)
3. [Hardware-Voraussetzungen](#hardware-voraussetzungen)
4. [Projektstruktur](#projektstruktur)
5. [Software-Komponenten im Detail](#software-komponenten-im-detail)
6. [Inbetriebnahme Schritt für Schritt](#inbetriebnahme-schritt-für-schritt)
7. [Einzelachsen-Bench beim Aufbau](#einzelachsen-bench-beim-aufbau)
8. [Installierbare Bench-Anwendung](#installierbare-bench-anwendung)
9. [Konfiguration anpassen](#konfiguration-anpassen)
10. [ROS2-Integration](#ros2-integration)
11. [Sicherheitshinweise](#sicherheitshinweise)
12. [Fehlerbehebung](#fehlerbehebung)

---

## Projektübersicht

Mobiler Pick-and-Place-Roboter mit 6 Freiheitsgraden zum Erkennen, Greifen,
Anheben und Ablegen von Objekten.

> **Aktueller kanonischer Stand (August 2026):** Die Hauptanwendung ist die
> Tkinter-GUI v4 in `host/gui.py`. Frühere lokale „Zero-Versionen“ mit GUI v3
> sind überholt. Vor der ersten Hardwarebewegung müssen die in
> `host/robot_config.yaml` markierten Getriebe-, Grenzwert-, Homing- und
> Geometrieparameter am realen Arm verifiziert werden.

| Eigenschaft | Wert |
|---|---|
| **Steuerung** | NVIDIA Jetson (Bildverarbeitung, IK, Modbus-Master) |
| **Antriebe** | 6 × ESS17-RS Closed-Loop-Schrittmotoren |
| **Kommunikation** | RS485 / Modbus RTU, 115200 Baud, 8N1 (Halbduplex, Daisy-Chain) |
| **Software** | Python 3.10+ (pymodbus, NumPy, SciPy, Tkinter) |
| **ROS2** | Foxy Fitzroy (optional, für Ökosystem-Integration) |

### Kernprinzip

**Kein Teensy / Arduino erforderlich!** Die ESS17-RS Motoren besitzen einen
integrierten Closed-Loop-Treiber mit Modbus-RTU-Interface. Der Jetson
kommuniziert direkt über einen USB-RS485-Adapter mit dem Daisy-Chain-Bus
aller 6 Motoren.

---

## Systemarchitektur

```
┌─────────────────────────────────────────────────────────────────────┐
│  NVIDIA Jetson                                                        │
│                                                                       │
│  ┌──────────┐  ┌──────────────┐  ┌────────────┐  ┌──────────────┐    │
│  │ gui.py   │  │ robot_       │  │ kinematics │  │ ROS2 Node    │    │
│  │ (Tkinter)│→ │ controller.py│→ │   .py      │  │ (optional)   │    │
│  └──────────┘  └──────┬───────┘  └────────────┘  └──────┬───────┘    │
│                       │                                  │            │
│                       ▼                                  │            │
│               ┌──────────────┐                           │            │
│               │  motor.py    │ ←─────────────────────────┘            │
│               └──────┬───────┘                                        │
│                      ▼                                                │
│               ┌──────────────┐                                       │
│               │modbus_comm.py│  pymodbus                             │
│               └──────┬───────┘                                       │
│                      ▼                                               │
│               ┌──────────────┐                                       │
│               │ USB-RS485    │  (isolierter Adapter!)                │
│               └──────┬───────┘                                       │
└──────────────────────┼───────────────────────────────────────────────┘
                       │
          RS485-Bus (A+ / B- / RGND), Daisy-Chain
                       │
    ┌──────┬──────┬──────┬──────┬──────┬──────┐
    │      │      │      │      │      │      │
  ESS17  ESS17  ESS17  ESS17  ESS17  ESS17  [120Ω]
  Adr.1  Adr.2  Adr.3  Adr.4  Adr.5  Adr.6  Term.
  (J1)   (J2)   (J3)   (J4)   (J5)   (J6)
 Basis  Schulter Ellb.  H.Rot  H.Kipp Flansch
```

### Datenfluss

1. **GUI/ROS2** → Benutzer gibt Zielwinkel oder XYZ-Koordinaten ein
2. **robot_controller.py** → Zustandsprüfung, Kollision, Synchronisation
3. **kinematics.py** → IK berechnet Gelenkwinkel aus XYZ (falls nötig)
4. **motor.py** → Setzt Modbus-Register (Position, Speed, Accel)
5. **modbus_comm.py** → Sendet FC06/FC16 Frames über RS485
6. **ESS17-RS** → Interner Closed-Loop regelt auf Zielposition

---

## Hardware-Voraussetzungen

| Komponente | Spezifikation | Hinweis |
|---|---|---|
| NVIDIA Jetson | Nano/Xavier/Orin | Python 3.10+ benötigt |
| ESS17-RS Motoren | 6 Stück, 24V DC | Adressen 1–6 per DIP-Schalter |
| USB-RS485-Adapter | **Galvanisch isoliert!** | z.B. Waveshare USB-RS485 |
| RS485-Bus | Twisted-Pair, geschirmt | Max. 1200m bei 115200 Baud |
| 120Ω Terminierung | Am letzten Motor | Verhindert Reflexionen |
| 24V Netzteil | Min. 5A (je nach Last) | Alle Motoren parallel |
| Hardware-Not-Aus | **PFLICHT!** | Trennt 24V zu allen Motoren |

### Verdrahtung RS485

```
Jetson USB → [USB-RS485-Adapter] → A+ ──┬── A+ Motor1 ── A+ Motor2 ── ... ── A+ Motor6
                                   B- ──┼── B- Motor1 ── B- Motor2 ── ... ── B- Motor6
                                  GND ──┴── GND Motor1 ── GND Motor2 ── ... ── GND Motor6
                                                                                    │
                                                                                 [120Ω]
                                                                              (Terminierung)
```

> ⚠️ **WICHTIG**: Nur am letzten Motor im Bus den 120Ω-Terminierungswiderstand aktivieren!

---

## Projektstruktur

```
Roboterarm/
├── README.md                          ← Diese Datei
├── Roboterarm-GUI starten.command     # macOS-Doppelklick-Starter
├── Roboterarm-Bench starten.command   # macOS-Starter für Einzelachsen-Test
├── .github/
│   ├── copilot-instructions.md        # KI-Assistenten-Kontext
│   └── workflows/tests.yml            # Automatische Python-Tests
│
├── host/                              # === PYTHON-STEUERUNG (Hauptanwendung) ===
│   ├── robot_config.yaml              # ⚙️ Hardware-Konfiguration (HIER ANPASSEN!)
│   ├── config.py                      # Lädt YAML → Python-Konstanten
│   ├── modbus_comm.py                 # RS485/Modbus RTU Low-Level
│   ├── motor.py                       # Einzelmotor-Abstraktion (ESS17-RS)
│   ├── robot_controller.py            # 6-Achs-Koordination + State Machine
│   ├── kinematics.py                  # Vorwärts-/Inverse Kinematik (DH)
│   ├── collision.py                   # Selbstkollisionsprüfung (Kapseln)
│   ├── trajectory.py                  # Trajektorienplanung (Linear, Spline)
│   ├── gui.py                         # Tkinter-GUI (Hauptprogramm)
│   ├── bench_gui.py                   # Einzelachsen-Aufbau-/Diagnose-GUI
│   ├── bench_controller.py            # Begrenzte Bench-Bewegungen
│   ├── bus_trace.py                   # RAW-/Register-Busaufzeichnung
│   ├── app_paths.py                   # Benutzerpfade für installierte Apps
│   ├── requirements.txt               # Python-Abhängigkeiten
│   ├── teach_points.json              # Gespeicherte Teach-Positionen (auto)
│   ├── logs/                          # Log-Dateien (auto-erzeugt)
│   │   └── roboterarm.log
│   └── tests/
│       └── test_core.py               # Unit-Tests (pytest)
│
├── ros2_ws/                           # === ROS2 FOXY WORKSPACE ===
│   └── src/
│       └── roboterarm_ros2/
│           ├── package.xml
│           ├── setup.py / setup.cfg
│           ├── config/
│           │   └── roboterarm_params.yaml
│           ├── launch/
│           │   └── roboterarm_launch.py
│           └── roboterarm_ros2/
│               ├── __init__.py
│               ├── robot_node.py      # ROS2-Node (Bridge zu Controller)
│               └── joint_commander.py # CLI-Tool zum Testen
│
├── docs/
│   ├── Roboterarm_Software_Uebersicht.md
│   ├── Einzelachsen_Bench.md
│   └── Installation_Windows_Ubuntu.md
│
├── packaging/                         # Native Windows-/Ubuntu-Pakete
│   ├── RoboterarmBench.spec           # Gemeinsamer PyInstaller-Build
│   ├── windows/installer.iss           # Windows-Setup mit Desktop-Symbol
│   └── linux/                          # DEB-Paket und App-Menü-Starter
│
└── firmware/                          # Historisches STEP/DIR-Experiment – nicht bauen/flashen
    └── ...
```

---

## Software-Komponenten im Detail

### `host/robot_config.yaml` – ⚙️ Zentrale Konfiguration

**Dies ist die wichtigste Datei für die Inbetriebnahme!** Alle hardwareabhängigen
Parameter werden hier definiert. Keine Python-Kenntnisse nötig.

| Parameter | Bedeutung | Muss angepasst werden? |
|---|---|---|
| `serial.port` | USB-Port des RS485-Adapters | ✅ JA |
| `joints[].gear_ratio` | Getriebe-Übersetzung pro Achse | ✅ JA |
| `joints[].limit_neg/pos` | Software-Endschalter (Grad) | ✅ JA |
| `joints[].homing_mode` | Origin-Modus laut ESS-RS Funktionshandbuch | ✅ JA |
| `homing.external_input_confirmed` | Freigabe nach Konfiguration des 24-V-Origin-Eingangs | ✅ JA |
| `motor.encoder_ppr` | Encoderauflösung des ESS-RS (1000 PPR) | ⚠️ Datenblattwert |
| `motor.position_units_per_rev` | Modbus-Positionsauflösung des Treibers | ✅ JA, einmessen |
| `speed.*` | Geschwindigkeiten und Rampen | ○ optional |
| `dh_parameters` | Armgeometrie für Kinematik | ✅ JA |
| `collision.segment_radii` | Kollisionsradien der Glieder | ⚠️ nachmessen |

### `host/config.py` – YAML-Loader + Konstanten

Liest `robot_config.yaml` und stellt alle Werte als Python-Konstanten bereit.
Enthält außerdem:
- `REG` Klasse: Alle Modbus-Register-Adressen (ESS17-RS)
- `CTRL` Klasse: Steuerwort-Bits
- Konvertierungsfunktionen: `angle_to_pulses()`, `pulses_to_angle()`, `joint_deg_per_sec_to_motor_rpm()`

### `host/modbus_comm.py` – RS485 Kommunikation

- Thread-safe (Lock pro Bustransaktion)
- Automatische Wiederholungsversuche bei Fehler
- 32-Bit Register R/W (High/Low Word)
- Bus-Scan: Findet alle Motoren auf dem Bus
- Ping-Funktion zur Verbindungsprüfung

### `host/motor.py` – ESS17-RS Motor-Abstraktion

Steuert einen einzelnen Motor über Modbus-Register:
- `enable()` / `disable()` – Motor bestromt/stromlos
- `move_to_position(target_deg, speed_rpm, accel_ms)` – Positionsfahrt
- `start_velocity(rpm)` – Dauerfahrt (Homing/Jog)
- `home(mode, wait)` – Referenzfahrt
- `stop()` / `emergency_stop()` – Normal-/Sofort-Stop
- `get_status()` – Position, Fehler, Flags lesen
- `is_in_position()` – Ziel erreicht?

### `host/robot_controller.py` – Zentrale Steuerung

**Zustandsautomat (State Machine):**
```
DISCONNECTED → CONNECTED → ENABLING → ENABLED → HOMING → READY ⇄ MOVING
                                                                 ↗
     Jeder Zustand kann → ERROR oder → STOPPED (NOTAUS)
```

**Kernfunktionen:**
- Achssynchronisation: Alle Achsen kommen gleichzeitig an
- Proportionale Rampen: Kurze Wege = kurze Beschleunigung
- Kollisionsprüfung vor jeder Bewegung
- Busy-Flag: Verhindert gleichzeitige Befehle
- Watchdog: Überwacht alle Motoren zyklisch
- Reconnect: Automatische Wiederverbindung (3 Versuche)
- Graceful Shutdown: Strg+C stoppt Motoren sicher
- Teach-In: Positionen speichern/laden/abspielen (JSON)

### `host/kinematics.py` – Kinematik

- Vorwärtskinematik: Gelenkwinkel → TCP-Position [x, y, z]
- Inverse Kinematik: TCP-Position → Gelenkwinkel (numerisch, scipy)
- DH-Parameter aus `robot_config.yaml`

### `host/collision.py` – Selbstkollisionserkennung

- Modelliert jeden Arm-Abschnitt als Zylinder/Kapsel
- Prüft Mindestabstand zwischen nicht-benachbarten Gliedern
- Pfadprüfung: Interpoliert Weg und prüft Zwischenpunkte

### `host/trajectory.py` – Trajektorienplanung

- Kartesische Linearinterpolation (TCP fährt gerade, Smoothstep-Profil)
- Kubische Splines durch Wegpunkte
- Proportionale Rampenberechnung (kurz→schnell, lang→sanft)
- Dauerabschätzung

### `host/gui.py` – Tkinter-Oberfläche

- 6 Slider für Gelenkwinkel mit Ist-Position-Anzeige
- Geschwindigkeit in °/s (benutzerfreundlich)
- Testmodus (begrenzte Geschwindigkeit)
- Busy-Flag deaktiviert Buttons während Bewegung
- Slider-Sync: Nach Bewegung zeigen Slider die Ist-Position
- NOTAUS-Button (immer aktiv, rot)
- Teach-In: Positionen speichern/laden per GUI
- State-Machine-Anzeige mit Farbcode
- Logging in `host/logs/roboterarm.log`

---

## Inbetriebnahme Schritt für Schritt

### Phase 1: Hardware vorbereiten

1. **Motoren adressieren**: DIP-Schalter an jedem ESS17-RS auf Adresse 1–6 setzen
   (siehe Motor-Handbuch für DIP-Switch-Tabelle)
2. **RS485-Bus verdrahten**: A+/B-/GND Daisy-Chain, 120Ω am letzten Motor
3. **USB-RS485-Adapter** an Jetson anschließen
4. **24V-Versorgung** anschließen (noch NICHT einschalten!)
5. **Hardware-Not-Aus** installieren und testen (trennt 24V)

### Phase 2: Software installieren

```bash
# Auf dem Jetson:
cd ~/roboterarm/host

# Python-Umgebung (empfohlen: venv)
python3 -m venv .venv
source .venv/bin/activate

# Abhängigkeiten installieren
pip install -r requirements.txt
```

### Phase 3: Konfiguration anpassen ⚙️

Öffne `host/robot_config.yaml` und passe folgende Werte an:

```yaml
serial:
  port: "auto"               # Linux /dev/ttyUSB0, Windows COM3

joints:
  - name: "Basis (J1)"
    gear_ratio: 50.0          # ← NACHMESSEN: Motor-Umdrehungen pro Gelenk-Umdrehung
    limit_neg: -150.0         # ← ANPASSEN: mechanisches Limit
    limit_pos: 150.0          # ← ANPASSEN: mechanisches Limit
    homing_mode: 0            # ← EXAKTEN Wert aus ESS-RS Funktionshandbuch übernehmen

homing:
  external_input_confirmed: false  # erst nach Treiber-I/O-Konfiguration auf true
```

> ⚠️ **GETRIEBE-ÜBERSETZUNG**: Die `gear_ratio` bestimmt, wie viele Motor-Umdrehungen
> für eine Gelenk-Umdrehung nötig sind. Falsche Werte → falsche Winkel → Crash-Gefahr!
>
> Berechnung: `gear_ratio = Zähne_Abtrieb / Zähne_Motor` (bei Zahnrädern)
> oder `gear_ratio = Übersetzung_Stufe1 × Übersetzung_Stufe2` (bei Getriebe)

DH-Parameter anpassen (Armgeometrie ausmessen):
```yaml
dh_parameters:
  # [a (m), alpha (rad), d (m), theta_offset (rad)]
  - [0.0,    1.5708,  0.10,  0.0]    # ← d = Höhe Basis bis J2
  - [0.25,   0.0,     0.0,   0.0]    # ← a = Länge Oberarm
  - [0.20,   0.0,     0.0,   0.0]    # ← a = Länge Unterarm
  - [0.0,    1.5708,  0.0,   0.0]    # ← Standard
  - [0.0,   -1.5708,  0.0,   0.0]    # ← Standard
  - [0.0,    0.0,     0.08,  0.0]    # ← d = Länge Flansch bis TCP
```

### Phase 4: Kommunikation testen

```bash
# Port prüfen (Linux)
ls /dev/ttyUSB*
# Berechtigung setzen (einmalig)
sudo usermod -a -G dialout $USER
# Danach neu anmelden!

# Erster Test: Bus scannen
python3 -c "
from modbus_comm import ModbusConnection
conn = ModbusConnection()
conn.connect('/dev/ttyUSB0')
found = conn.scan_bus()
print(f'Gefundene Motoren: {found}')
conn.disconnect()
"
```

**Erwartete Ausgabe**: `Gefundene Motoren: [1, 2, 3, 4, 5, 6]`

Falls keine Motoren gefunden:
- Verkabelung prüfen (A/B nicht vertauscht?)
- Baudrate prüfen (Motoren auf 115200 eingestellt?)
- Terminierung prüfen (120Ω nur am Ende)
- Adapter-Port korrekt? (`dmesg | grep ttyUSB`)

### Phase 5: Einzelmotor testen (Vorsicht!)

```bash
python3 -c "
from modbus_comm import ModbusConnection
from motor import ESS17Motor

conn = ModbusConnection()
conn.connect('/dev/ttyUSB0')

# Motor 1 (Basis) testen – VORSICHT: Arm bewegt sich!
m = ESS17Motor(conn, slave_id=1, joint_index=0)
m.enable()
print(f'Status: {m.get_status()}')

# Kleine Testbewegung (5°)
m.move_to_position(target_deg=5.0, speed_rpm=10, wait=True)
print('Position erreicht!')

m.disable()
conn.disconnect()
"
```

> ⚠️ **ACHTUNG**: Beim ersten Test IMMER:
> - Arm frei beweglich (nichts im Weg)
> - Hand am Not-Aus
> - Testmodus verwenden (langsame Geschwindigkeit)
> - Nur kleine Winkel (±5°) testen

### Phase 6: GUI starten

```bash
cd ~/roboterarm/host
source .venv/bin/activate
python3 gui.py
```

Unter macOS kann alternativ `Roboterarm-GUI starten.command` per Doppelklick
gestartet werden. Der Starter bevorzugt die virtuelle Umgebung `host/.venv`
und meldet verständlich, wenn Python oder benötigte Pakete fehlen.

**Workflow in der GUI:**
1. Port eintragen → **Verbinden** klicken
2. **Homing** durchführen (Referenzfahrt)
3. Slider auf Zielwinkel stellen → **Alle fahren**
4. Teach-In: Position speichern unter Name → **Speichern**

### Phase 7: Einzelachsen-Bench (optional während des Aufbaus)

Siehe [Einzelachsen-Bench beim Aufbau](#einzelachsen-bench-beim-aufbau).

### Phase 8: ROS2 (optional)

Siehe [ROS2-Integration](#ros2-integration) weiter unten.

---

## Einzelachsen-Bench beim Aufbau

Für frühe Bauphasen gibt es ein separates Tool, das mit **nur einem**
angeschlossenen ESS17-RS arbeitet. Es verlangt deshalb weder sechs Motoren
noch ein vollständiges Homing des Roboterarms.

```bash
cd ~/roboterarm/host
source .venv/bin/activate
python3 bench_gui.py
```

Unter macOS kann `Roboterarm-Bench starten.command` per Doppelklick verwendet
werden.

Funktionen:

- frei wählbare Modbus-Adresse 1–247 und Achsprofil J1–J6;
- einzelne langsame Schritte in Motorumdrehungen oder konfigurierten
  Gelenkgraden;
- begrenzte Session-Bewegungshülle um die Startposition;
- Pendeltest zum Verteilen von Schmiermittel;
- Blockadeerkennung über Motoralarm, Ziel-Timeout und fehlenden
  Positionsfortschritt;
- kontrollierter Einzelachsen-Homing-Test mit expliziter Freigabe;
- read-only Registerdiagnose;
- Live-Buslog mit rohen RTU-Frames und dekodierten Registeroperationen;
- CSV-Aufzeichnung in einem dauerhaft beschreibbaren Benutzerordner.

Die vollständige Bedienfolge steht in
[`docs/Einzelachsen_Bench.md`](docs/Einzelachsen_Bench.md).

## Installierbare Bench-Anwendung

Die Bench steht ohne separate Python-Installation als native Anwendung bereit:

- **Windows 10/11 x64:** Setup-EXE mit Startmenü- und optionalem Desktop-Symbol
  sowie eine portable ZIP-Datei;
- **Ubuntu 22.04+ amd64:** DEB-Paket für Intel-/AMD-PCs;
- **Ubuntu 22.04+ arm64:** DEB-Paket für ARM-Systeme, darunter NVIDIA Jetson
  mit JetPack 6.

Die Pakete werden auf dem jeweiligen Zielbetriebssystem gebaut und führen vor
der Bereitstellung einen Hardware-freien Selbsttest durch. Unter Ubuntu wird
zusätzlich ein realer GUI-Start in einem virtuellen Display geprüft. Details zu
Installation, Datenpfaden und USB-RS485-Rechten stehen in
[`docs/Installation_Windows_Ubuntu.md`](docs/Installation_Windows_Ubuntu.md).

---

## Konfiguration anpassen

### Werte die du MESSEN musst

| Parameter | Wie messen? | Beispiel |
|---|---|---|
| `gear_ratio` | Getriebe-Datenblatt oder Motor 1× drehen und Gelenk-Grad zählen | 50.0 |
| `limit_neg/pos` | Gelenk manuell an Anschlag fahren, Grad ablesen | -150 / +150 |
| `dh_parameters[].a` | Abstand zwischen Gelenkachsen messen (Meter!) | 0.25 |
| `dh_parameters[].d` | Versatz entlang Gelenkachse messen (Meter!) | 0.10 |
| `collision.segment_radii` | Durchmesser der Arm-Segmente / 2 (Meter!) | 0.035 |

### Homing mit ESS17-RS

Den Referenzschalter direkt an einen 24-V-I/O-Eingang des jeweiligen ESS-RS
führen und diesen Eingang mit der Hersteller-Software als Origin/Homing
parametrieren. Der Jetson startet die Referenzfahrt danach ausschließlich per
RS485. Der genaue Wert von `homing_mode` ist aus dem zum Motor gehörenden
Funktionshandbuch zu übernehmen – keine Modusnummer aus anderen Treiberserien
übertragen. Erst danach `homing.external_input_confirmed: true` setzen.

### Geschwindigkeit tunen

```yaml
speed:
  default_deg_per_sec: 30.0     # Alltagsgeschwindigkeit
  test_max_deg_per_sec: 10.0    # Sicher für Erstinbetriebnahme
  default_accel_ms: 500         # ↑ höher = sanftere Rampe
  min_accel_ms: 100             # Untergrenze (kurze Wege)
  max_accel_ms: 2000            # Obergrenze (lange Wege)
```

---

## ROS2-Integration

### Voraussetzungen

- ROS2 Foxy Fitzroy installiert (Ubuntu 20.04)
- `host/`-Paket funktioniert standalone

### Build

```bash
cd ~/roboterarm/ros2_ws
source /opt/ros/foxy/setup.bash
colcon build --packages-select roboterarm_ros2
source install/setup.bash
```

### Starten

```bash
# Standard (manuelles Verbinden über Service)
ros2 launch roboterarm_ros2 roboterarm_launch.py

# Mit Auto-Connect
ros2 launch roboterarm_ros2 roboterarm_launch.py \
    port:=/dev/ttyUSB0 auto_connect:=true speed_deg_s:=45.0
```

### ROS2-Interface

| Typ | Topic/Service | Msg-Type | Beschreibung |
|-----|------|----------|--------------|
| **Pub** | `~/joint_states` | sensor_msgs/JointState | Ist-Winkel in rad (10 Hz) |
| **Pub** | `~/tcp_position` | geometry_msgs/PointStamped | TCP xyz in Metern |
| **Pub** | `~/robot_state` | std_msgs/String | State Machine Status |
| **Sub** | `~/joint_command` | sensor_msgs/JointState | Zielwinkel in **rad** |
| **Sub** | `~/cartesian_command` | geometry_msgs/PointStamped | Ziel xyz (m) |
| **Srv** | `~/enable` | std_srvs/Trigger | Motoren aktivieren |
| **Srv** | `~/disable` | std_srvs/Trigger | Motoren deaktivieren |
| **Srv** | `~/home` | std_srvs/Trigger | Referenzfahrt |
| **Srv** | `~/stop` | std_srvs/Trigger | Normal-Stop |
| **Srv** | `~/emergency_stop` | std_srvs/Trigger | NOTAUS |
| **Srv** | `~/clear_error` | std_srvs/Trigger | Alarm löschen |

### Typischer ROS2-Workflow

```bash
# Terminal 1: Node starten
ros2 launch roboterarm_ros2 roboterarm_launch.py auto_connect:=true

# Terminal 2: Homing
ros2 service call /roboterarm_node/home std_srvs/srv/Trigger

# Terminal 3: Fahren (Grad → Hilfstool wandelt in rad)
ros2 run roboterarm_ros2 joint_commander -- 45 -30 60 0 0 0

# Terminal 4: Status beobachten
ros2 topic echo /roboterarm_node/joint_states
ros2 topic echo /roboterarm_node/robot_state
```

> 📝 **HINWEIS**: Der ROS2-Node importiert den `host/`-Code direkt (kein Duplizieren).
> Änderungen an `robot_config.yaml` wirken sich auch auf den ROS2-Node aus.

---

## Sicherheitshinweise

### ⚠️ PFLICHT-Maßnahmen

1. **Hardware-Not-Aus** ist PFLICHT und muss 24V direkt trennen
2. Software-NOTAUS ist **kein Personenschutz** – nur Komfortfunktion
3. Bei Erstinbetriebnahme **immer Testmodus** verwenden (10°/s max)
4. **Niemals** in den Arbeitsbereich greifen während Motoren aktiv
5. **Getriebe-Übersetzung** dreimal prüfen (falsch = unkontrollierte Bewegung)

### Software-Schutzmaßnahmen

| Schutz | Implementierung |
|---|---|
| Software-Endschalter | `JOINT_LIMITS_DEG` in YAML |
| Kollisionserkennung | `collision.py` prüft Selbstkollision |
| Geschwindigkeitslimit | Testmodus begrenzt auf 10°/s |
| Busy-Flag | Verhindert gleichzeitige Befehle |
| Watchdog | Erkennt Alarme und Verbindungsverlust |
| Zustandsautomat | Verhindert Fahrt ohne Homing |

---

## Fehlerbehebung

### Keine Motoren gefunden

| Prüfpunkt | Lösung |
|---|---|
| Port falsch? | `ls /dev/ttyUSB*` (Linux), Gerätemanager (Windows) |
| Berechtigung? | `sudo usermod -a -G dialout $USER` + Neuanmeldung |
| Baudrate? | Motor-DIP auf 115200 prüfen |
| A/B vertauscht? | A und B am Adapter tauschen |
| Terminierung? | 120Ω nur am letzten Motor |
| 24V aus? | Netzteil einschalten! |

### Motor hat Alarm

```bash
# In GUI: Zustand zeigt "ERROR"
# Lösung: NOTAUS → Clear Error → Enable → Homing
```

Häufige Alarme (ESS17-RS):
- **Überstrom**: Mechanische Blockade, Last zu hoch
- **Encoder-Fehler**: Kabel prüfen, Encoder defekt
- **Überspannung**: Bremsenergie (großer Motor, schnelles Stoppen)

### Falsche Positionen

- `gear_ratio` in YAML prüfen (häufigste Ursache!)
- Test: Motor 1 volle Umdrehung → Gelenk muss genau berechnetem Winkel entsprechen
- Formel: `Gelenk-Grad = 360° / gear_ratio` pro Motor-Umdrehung

### Homing schlägt fehl

- `homing_mode` passend zum Sensor gewählt?
- ESS-RS-I/O im Treiber als Origin/Homing parametriert?
- `homing.external_input_confirmed` erst nach Hardwaretest auf `true` gesetzt?
- Nicht den Software-Timeout erhöhen, bevor Verdrahtung und Treiberparameter geprüft sind.

---

## Abhängigkeiten

```
numpy>=1.24          # Lineare Algebra, Kinematik
scipy>=1.10          # Inverse Kinematik (Optimierung)
pymodbus>=3.6        # Modbus RTU Kommunikation
pyyaml>=6.0          # Konfigurationsdatei laden
```

Optional (für ROS2):
```
ros-foxy-desktop     # ROS2 Foxy Basisinstallation
```

---

## Lizenz

MIT

---

*Letzte Aktualisierung: August 2026*
