# ESS17-RS Einzelachsen-Bench

Das Bench-Tool ist für den schrittweisen mechanischen Aufbau gedacht. Es
benötigt weder einen vollständigen Arm noch sechs erreichbare Motoren. Pro
Session wird genau ein ESS17-RS über seine Modbus-Adresse ausgewählt.

## Start

```bash
cd host
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python3 bench_gui.py
```

Unter macOS kann anschließend `Roboterarm-Bench starten.command` im
Projektordner doppelt angeklickt werden.

Für Windows und Ubuntu gibt es installierbare Pakete, die weder Python noch
eine virtuelle Umgebung benötigen. Siehe
[`Installation_Windows_Ubuntu.md`](Installation_Windows_Ubuntu.md).

## Empfohlener Ablauf für ein neues Segment

1. Nur das zu prüfende Segment mechanisch abstützen und den Hardware-Not-Aus
   erreichbar halten.
2. Port, Modbus-Adresse und das passende Achsprofil J1–J6 wählen.
3. Mit **Scannen** prüfen, ob der Motor antwortet, dann **Verbinden**.
4. Im Tab **Bus-Log** die CSV-Aufzeichnung starten.
5. **Enable** drücken und zunächst diese konservativen Werte verwenden:
   - Schritt: `0,02` bis `0,05` Motorumdrehungen
   - Geschwindigkeit: `3` bis `5 rpm`
   - Bewegungshülle: `0,25` Motorumdrehungen
   - Blockade-Zeit: `2 s`
6. Mit `− Schritt` und `+ Schritt` beide Richtungen einzeln prüfen.
7. Für Schmiermittel den Pendeltest mit kleiner Amplitude und wenigen Zyklen
   starten. Erst nach einem erfolgreichen Durchlauf schrittweise erhöhen.
8. Busaufzeichnung stoppen. Die GUI zeigt den vollständigen Speicherpfad an.
   Im Quellcodebetrieb liegt die CSV im Benutzer-Logordner, ebenso wie bei
   installierten Anwendungen.

## Bewegungseinheiten

- **Motorumdrehungen** verwenden ausschließlich die konfigurierte
  ESS17-RS-Positionsauflösung. Das ist für lose Motoren und frühe
  Baugruppen meist die eindeutigere Einheit.
- **Gelenkgrad (Achsprofil)** verwendet zusätzlich die in
  `robot_config.yaml` eingetragene Getriebeübersetzung und die
  Gelenkgrenzen. Diese Werte müssen zur montierten Mechanik passen.

Beim Verbinden merkt sich das Tool die aktuelle Motorposition als
Session-Zentrum. Nicht referenzierte Bewegungen dürfen die eingestellte
symmetrische Bewegungshülle um dieses Zentrum nicht verlassen. Nach einem
bewussten mechanischen Umbau kann die aktuelle Position als neues Zentrum
gesetzt werden.

## Schmier- und Blockadetest

Der Zyklustest fährt abwechselnd zu zwei Endpunkten und am Ende zurück zur
Startposition. Jede Teilfahrt wird beendet, wenn eines dieser Kriterien
eintritt:

- ESS17-RS meldet einen Alarm, beispielsweise zu große Positionsabweichung;
- das Ziel wird nicht innerhalb des Bewegungs-Timeouts erreicht;
- trotz verbleibender Zielabweichung ändert sich die Istposition für die
  eingestellte Blockade-Zeit nicht ausreichend;
- Stop oder Software-NOTAUS wird gedrückt.

Der Test misst nur Daten, die der ESS17-RS über Modbus bereitstellt. Eine
direkte Drehmoment- oder Strommessung ist mit den aktuell bekannten Registern
nicht implementiert.

## Bus-Log

Der Bus-Tab zeigt zwei Ebenen:

- `RAW`: gesendete und empfangene RTU-Telegramme in Hex inklusive CRC;
- `OP`: dekodierte Lese-/Schreiboperationen mit Slave- und Registeradresse.

Die CSV enthält Zeitstempel, Richtung, Ebene, Slave, Register, Werte und rohe
Bytes. Es werden die Telegramme des Tools aufgezeichnet; das ist kein
unabhängiger passiver RS485-Analysator für einen zweiten Master.

## Homing-Test

Der Homing-Test ist absichtlich separat freizugeben:

1. Referenzschalter an den Origin-Eingang des gewählten ESS17-RS anschließen.
2. Eingang mit der Herstellerkonfiguration als Origin/Homing parametrieren.
3. Exakten Homing-Modus aus dem zum Motor gehörenden Handbuch eintragen.
4. Motor enablen.
5. Bestätigungsfeld aktivieren und den Dialog bestätigen.

Erfolg wird nur gemeldet, wenn das Tool eine reale Positionsänderung oder
Geschwindigkeit beobachtet und der Antrieb danach am erwarteten Homing-Offset
stillsteht. Ein von Beginn an stillstehender Motor gilt nicht als erfolgreich
referenziert.

## Registerdiagnose

Die Registerdiagnose ist nur lesend. Eine Adresse kann hexadezimal
(`0x0007`) oder dezimal eingegeben werden. Beliebige Registerschreibzugriffe
sind nicht Teil des Tools, damit ein Tippfehler keine persistenten Treiber-
oder Bewegungsparameter verändert.
