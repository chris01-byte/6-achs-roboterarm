#!/bin/bash
# macOS-Doppelklick-Starter für das Einzelachsen-Inbetriebnahme-Tool.

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
HOST_DIR="$SCRIPT_DIR/host"

if [ -x "$HOST_DIR/.venv/bin/python3" ]; then
    PYTHON_BIN="$HOST_DIR/.venv/bin/python3"
elif [ -x "$SCRIPT_DIR/.venv/bin/python3" ]; then
    PYTHON_BIN="$SCRIPT_DIR/.venv/bin/python3"
elif command -v python3 >/dev/null 2>&1; then
    PYTHON_BIN="$(command -v python3)"
else
    echo "Fehler: Python 3 wurde nicht gefunden."
    read -n 1 -s -r -p "Beliebige Taste zum Schließen..."
    exit 1
fi

cd "$HOST_DIR" || exit 1

if ! "$PYTHON_BIN" -c "import sys; raise SystemExit(0 if sys.version_info >= (3, 10) else 1)"; then
    echo "Fehler: Python 3.10 oder neuer wird benötigt."
    read -n 1 -s -r -p "Beliebige Taste zum Schließen..."
    exit 1
fi

if ! "$PYTHON_BIN" -c "import tkinter, numpy, scipy, yaml, pymodbus, serial" 2>/dev/null; then
    echo "Fehler: Python-Abhängigkeiten fehlen."
    echo "Bitte zuerst im Projektordner ausführen:"
    echo "  cd host"
    echo "  python3 -m venv .venv"
    echo "  .venv/bin/python3 -m pip install -r requirements.txt"
    read -n 1 -s -r -p "Beliebige Taste zum Schließen..."
    exit 1
fi

echo "Starte Einzelachsen-Bench mit $PYTHON_BIN ..."
"$PYTHON_BIN" bench_gui.py
status=$?

if [ "$status" -ne 0 ]; then
    echo
    echo "Das Bench-Tool wurde mit Fehlercode $status beendet."
    read -n 1 -s -r -p "Beliebige Taste zum Schließen..."
fi

exit "$status"
