#!/usr/bin/env bash
# OBD-Tool unter Linux (Ubuntu, Debian, Linux Mint ...) starten.
# Beim ersten Start prüft das Skript, ob alles da ist, und bietet an, es einzurichten:
#   - python3-tk (Fensteroberfläche) und python3-serial (pyserial) über apt
#   - Mitgliedschaft in der Gruppe "dialout" (Zugriff auf /dev/ttyUSB0 usw.)
#
#   ./start.sh            Programm starten
#   ./start.sh --demo     gleich im Demo-Modus starten (ohne Auto)
#   ./start.sh --desktop  Eintrag "OBD-Tool" im Anwendungsmenü anlegen

cd "$(dirname "$(readlink -f "$0")")" || exit 1
DIR="$(pwd)"

ask() {   # ask "Frage" -> 0 bei Ja (Enter = Ja)
    local a
    [ -t 0 ] || return 1
    read -r -p "$1 [J/n] " a
    case "$a" in [nN]*) return 1 ;; *) return 0 ;; esac
}

PY=$(command -v python3)
if [ -z "$PY" ]; then
    echo "python3 wurde nicht gefunden. Installieren mit:  sudo apt install python3"
    exit 1
fi
if ! "$PY" -c 'import sys; sys.exit(0 if sys.version_info >= (3, 9) else 1)'; then
    echo "Python 3.9 oder neuer wird gebraucht, gefunden: $("$PY" --version 2>&1)"
    exit 1
fi

# ── Pakete ────────────────────────────────────────────────────────────
missing=""
"$PY" -c 'import tkinter' >/dev/null 2>&1 || missing="$missing python3-tk"
"$PY" -c 'import serial' >/dev/null 2>&1 || missing="$missing python3-serial"
if [ -n "$missing" ]; then
    echo "Es fehlen Pakete:$missing"
    if command -v apt-get >/dev/null 2>&1 && ask "Jetzt mit 'sudo apt install$missing' installieren?"; then
        # shellcheck disable=SC2086
        sudo apt-get install -y $missing || { echo "Installation fehlgeschlagen."; exit 1; }
    else
        echo "Bitte von Hand installieren:  sudo apt install$missing"
        echo "(andere Distributionen: Paket für Tkinter und pyserial über den Paketmanager)"
        "$PY" -c 'import tkinter' >/dev/null 2>&1 || exit 1
        # ohne pyserial geht wenigstens der Demo-Modus
    fi
fi

# ── Zugriffsrechte auf den seriellen Anschluss ───────────────────────
if [ "$(id -u)" != "0" ] && getent group dialout >/dev/null 2>&1; then
    if ! id -nG | tr ' ' '\n' | grep -qx dialout; then
        if getent group dialout | cut -d: -f4 | tr ',' '\n' | grep -qx "$USER"; then
            echo "Hinweis: Du bist schon in der Gruppe 'dialout', aber erst nach dem nächsten"
            echo "Anmelden wirksam. Bis dahin bitte einmal ab- und wieder anmelden (oder neu starten)."
        else
            echo "Für den Zugriff auf den OBD-Adapter (/dev/ttyUSB0 usw.) muss dein Benutzer"
            echo "in der Gruppe 'dialout' sein."
            if ask "Jetzt mit 'sudo usermod -aG dialout $USER' hinzufügen?"; then
                sudo usermod -aG dialout "$USER" && {
                    echo "Erledigt. Wirksam erst nach dem nächsten Anmelden:"
                    echo "bitte einmal ab- und wieder anmelden (oder neu starten)."
                }
            else
                echo "Von Hand:  sudo usermod -aG dialout $USER  und danach neu anmelden."
            fi
        fi
    fi
fi

# ── brltty schnappt sich manche USB-Seriell-Wandler (CH340/CH341) ────
if ! ls /dev/ttyUSB* >/dev/null 2>&1 && command -v brltty >/dev/null 2>&1 \
        && command -v lsusb >/dev/null 2>&1 && lsusb 2>/dev/null | grep -qi '1a86:7523'; then
    echo "Hinweis: Ein CH340-Wandler steckt, aber /dev/ttyUSB0 fehlt. Das liegt fast immer an"
    echo "'brltty' (Braillezeilen-Dienst). Abhilfe:  sudo apt remove brltty  (siehe README)"
fi

# ── Menüeintrag ──────────────────────────────────────────────────────
if [ "$1" = "--desktop" ]; then
    apps="$HOME/.local/share/applications"
    mkdir -p "$apps"
    cat > "$apps/obd-tool.desktop" <<EOF
[Desktop Entry]
Type=Application
Name=OBD-Tool
Comment=Fehlercodes und Live-Werte über ELM327
Exec="$DIR/start.sh"
Path=$DIR
Icon=utilities-system-monitor
Terminal=false
Categories=Utility;
EOF
    chmod +x "$apps/obd-tool.desktop"
    echo "Menüeintrag angelegt: OBD-Tool (Anwendungen anzeigen → \"OBD\" tippen)."
    exit 0
fi

exec "$PY" obd_tool.py "$@"
