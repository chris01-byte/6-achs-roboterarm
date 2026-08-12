Roboterarm Bench für Ubuntu
===========================

PAKET AUSWÄHLEN
- amd64: normale Intel-/AMD-PCs
- arm64: ARM-Systeme wie NVIDIA Jetson

INSTALLATION
Die .deb-Datei doppelt anklicken und mit der Ubuntu-Anwendungsverwaltung
installieren. Alternativ im Terminal:

  sudo apt install ./roboterarm-bench_VERSION_ARCHITEKTUR.deb

Danach befindet sich "Roboterarm Bench" im Anwendungsmenü.

USB-RS485-BERECHTIGUNG
Falls der Port nicht geöffnet werden kann, den Benutzer einmalig zur Gruppe
"dialout" hinzufügen und danach ab- und wieder anmelden:

  sudo usermod -aG dialout "$USER"

BENUTZERDATEN
- Konfiguration: ~/.config/roboterarm-bench/robot_config.yaml
- Logs und CSV:  ~/.local/state/roboterarm-bench/logs

Die Anwendung verbindet sich nicht automatisch und sendet beim Start keine
Motorbefehle. Standardport unter Ubuntu ist /dev/ttyUSB0.
