# Roboterarm Bench als Windows-/Ubuntu-Anwendung

Die Pakete enthalten Python, Tk und alle benötigten Python-Module. Auf dem
Zielsystem müssen deshalb weder Python noch `pip` installiert werden. Beim
Programmstart wird keine Busverbindung aufgebaut und kein Motorbefehl gesendet.

## Windows 10/11 x64

Empfohlen ist `Roboterarm-Bench-<Version>-Windows-x64-Setup.exe`:

1. Setup doppelt anklicken.
2. **Desktop-Verknüpfung erstellen** aktiviert lassen.
3. Danach **Roboterarm Bench** auf dem Desktop oder im Startmenü öffnen.

Alternativ enthält `Roboterarm-Bench-<Version>-Windows-x64-Portable.zip` eine
direkt startbare `RoboterarmBench.exe`. Die ZIP zuerst vollständig entpacken.

Da das Projekt kein kommerzielles Code-Signing-Zertifikat besitzt, kann
Windows beim ersten Start **Unbekannter Herausgeber** anzeigen. Die SHA-256-
Prüfsumme liegt jedem Build bei.

Standardport ist `COM3`. Eine abweichende Nummer steht im Windows-Geräte-
Manager unter **Anschlüsse (COM & LPT)**.

Benutzerdaten:

- Konfiguration: `%APPDATA%\Roboterarm Bench\robot_config.yaml`
- Programm- und Buslogs: `%LOCALAPPDATA%\Roboterarm Bench\logs`

## Ubuntu 22.04+ auf PC oder Jetson

Das passende DEB auswählen:

- `amd64` für übliche Intel-/AMD-PCs;
- `arm64` für ARM-Systeme, insbesondere NVIDIA Jetson mit JetPack 6.

Die Pakete werden auf Ubuntu 22.04 gebaut. Ein Jetson mit JetPack 5 oder eine
andere Ubuntu-20.04-Installation benötigt einen separat darauf basierenden
Build; das hier angebotene Paket ist dafür nicht vorgesehen.

Die Datei kann mit der Ubuntu-Anwendungsverwaltung geöffnet oder im Terminal
installiert werden:

```bash
sudo apt install ./roboterarm-bench_<Version>_amd64.deb
```

Auf einem Jetson im Dateinamen `arm64` verwenden. Danach befindet sich
**Roboterarm Bench** im Anwendungsmenü und kann dort an Dock oder Desktop
angeheftet werden.

Für den USB-RS485-Port benötigt der Benutzer unter Ubuntu üblicherweise die
Gruppe `dialout`:

```bash
sudo usermod -aG dialout "$USER"
```

Danach einmal vollständig ab- und wieder anmelden. Standardport ist
`/dev/ttyUSB0`; tatsächlich vorhandene Ports zeigt beispielsweise
`ls /dev/ttyUSB* /dev/ttyACM*`.

Benutzerdaten:

- Konfiguration: `~/.config/roboterarm-bench/robot_config.yaml`
- Programm- und Buslogs: `~/.local/state/roboterarm-bench/logs`

## Reproduzierbarer Build

Der manuell startbare GitHub-Workflow **Desktop-Pakete** baut die Anwendung
nativ auf Windows x64, Ubuntu amd64 und Ubuntu arm64. Jeder Job prüft das
gebündelte Programm mit `--self-test`; Ubuntu startet zusätzlich das echte
Tk-Fenster in einem virtuellen Display und installiert das erzeugte DEB erneut.

PyInstaller wird bewusst auf jedem Zielsystem separat ausgeführt, da es kein
Cross-Compiler ist. Die erzeugten Pakete und SHA-256-Prüfsummen werden als
GitHub-Actions-Artefakte bereitgestellt.
