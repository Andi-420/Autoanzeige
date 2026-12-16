# OBD-Tool für den Laptop

Kleines Programm (Python) für **Windows und Linux (Ubuntu)**, das über den ELM327 am Seriell-USB-Wandler
Fehlercodes und Live-Werte liest. Es nutzt dieselben Abfragen wie die Anzeige im
Auto (`OBD.ino`), also auch die Öltemperatur des Fabia 3 (`22 11BD` am Motorsteuergerät).

| Reiter | Inhalt |
|---|---|
| **Live-Werte** | Drehzahl, Ladedruck (mit Maximum), Öl, Kühlwasser, Ansaugluft, Katalysator, Zündwinkel, Batterie, Geschwindigkeit, Motorlast, Drosselklappe, Saugrohrdruck. Auf Wunsch als CSV-Datei mitschreiben |
| **Fehlercodes** | gespeicherte (Mode 03), anstehende (Mode 07) und permanente (Mode 0A) Codes aller abgasrelevanten Steuergeräte, Zustand der Motorkontrollleuchte. Dazu der Fehlerspeicher des Motorsteuergeräts direkt (UDS), mit herstellerspezifischen Codes und Fehlerart. Löschen (Mode 04) mit Sicherheitsabfrage |
| **Zündaussetzer** | Aussetzer-Zähler pro Zylinder aus dem genormten Zündaussetzer-Test des Motorsteuergeräts (Mode 06): aktueller Fahrzyklus, Mittel der letzten 10 Fahrzyklen und was seit dem ersten Lesen dazugekommen ist. Auf Wunsch alle 5 s neu lesen. Nur lesend |
| **Steuergerät** | direkter Zugriff aufs Motorsteuergerät (nur lesend): Teilenummer und Softwareversion, beliebige Kennnummern lesen (Mode 22), einen Bereich durchsuchen wie die Öl-Suche am Display, gefundene Werte als eigene Live-Kacheln speichern |
| **Fahrzeug** | Fahrgestellnummer, Adapter, Protokoll, Spannung und die Liste der Werte, die das Auto über OBD liefert |
| **Terminal** | eigene Befehle an den ELM327 schicken (z. B. `ATRV`, `010C`) und die komplette Kommunikation mitlesen |

## Installation (Windows 11)

1. **Python** von <https://www.python.org/downloads/> installieren (Version 3.9 oder neuer).
   Im ersten Fenster des Installers **„Add python.exe to PATH“** anhaken.
   Tkinter (die Fensteroberfläche) ist dabei automatisch mit installiert.
2. Den Ordner `laptop-tool` aus dem Repo irgendwohin kopieren, z. B. nach `Dokumente\OBD-Tool`.
   Er gehört **nicht** in den Arduino-Sketch-Ordner (stört dort aber auch nicht).
3. **`start.bat` doppelklicken.** Beim ersten Start wird automatisch `pyserial` installiert
   (braucht einmal Internet). Danach öffnet sich das Fenster.

Alternativ in der Eingabeaufforderung: `py -m pip install pyserial` und `py obd_tool.py`.

## Installation (Linux / Ubuntu)

Getestet mit Ubuntu 24.04, geht genauso unter Ubuntu 22.04, Linux Mint und Debian.
Python ist bei Ubuntu schon dabei, es fehlen nur zwei Pakete und ein Zugriffsrecht.
Das erledigt `start.sh` beim ersten Start, wenn man es lässt.

1. Den Ordner `laptop-tool` aus dem Repo irgendwohin kopieren, z. B. nach `~/OBD-Tool`.
2. Terminal öffnen (Strg+Alt+T) und starten:
   ```
   cd ~/OBD-Tool
   chmod +x start.sh
   ./start.sh
   ```
   Beim ersten Start fragt das Skript zweimal nach (einfach Enter drücken, dann das eigene Passwort):
   - fehlende Pakete installieren: `sudo apt install python3-tk python3-serial`
     (`python3-tk` ist die Fensteroberfläche, `python3-serial` der Zugriff auf den Adapter),
   - deinen Benutzer in die Gruppe **`dialout`** aufnehmen: `sudo usermod -aG dialout $USER`.
     Ohne die darf ein normaler Benutzer nicht auf `/dev/ttyUSB0` zugreifen.
     **Danach einmal ab- und wieder anmelden** (oder neu starten), sonst wirkt es noch nicht.
3. Wer lieber ein Symbol im Anwendungsmenü möchte: einmal `./start.sh --desktop` ausführen.
   Danach findet man „OBD-Tool“ über „Anwendungen anzeigen“ und kann es auch ans Dock anheften.

Alles von Hand statt mit dem Skript:
```
sudo apt install python3-tk python3-serial
sudo usermod -aG dialout $USER      # danach ab- und wieder anmelden
python3 obd_tool.py
```
`pip install pyserial` geht unter Ubuntu ab 23.04 nicht mehr ohne Weiteres („externally-managed-environment“),
deshalb das apt-Paket `python3-serial` nehmen.

## Benutzung

1. ELM327 ans Auto stecken (er bekommt seinen Strom aus dem OBD-Stecker), Seriell-USB-Wandler an den Laptop.
2. **Zündung an** (für Live-Werte Motor an).
3. Oben bei **Anschluss** den Anschluss des Wandlers wählen. Nach dem Einstecken **↻** drücken.
   - **Windows:** ein COM-Port. Welcher es ist, steht im Geräte-Manager unter „Anschlüsse (COM & LPT)“.
   - **Linux:** meist `/dev/ttyUSB0` (Wandler mit FTDI-, CH340- oder PL2303-Chip) oder `/dev/ttyACM0`.
     Die USB-Adapter stehen in der Liste oben. Welches Gerät beim Einstecken dazukommt, zeigt
     `ls /dev/ttyUSB* /dev/ttyACM*` im Terminal. Bluetooth-Adapter siehe unten.
     In der Liste stehen nur Anschlüsse, hinter denen wirklich ein Gerät steckt. Die 32 leeren
     `/dev/ttyS0` … `/dev/ttyS31`, die Linux immer anlegt, sind ausgeblendet. Mit dem Haken
     **„alle“** neben ↻ erscheinen sie wieder (das Programm merkt sich die Einstellung).
4. **Baud: Auto** probiert 38400, 9600, 115200, 57600 und 230400 durch.
   Die Anzeige im Auto nutzt 38400; wenn du die Rate kennst, geht das Verbinden mit fester Rate schneller.
5. **Verbinden.** Unten rechts stehen dann Adapter, Protokoll (beim Fabia: ISO 15765-4 CAN 11 Bit, 500 kbit/s) und Spannung.

Port und Baudrate merkt sich das Programm für den nächsten Start (Windows: `%USERPROFILE%\.obd_tool.json`,
Linux: `~/.obd_tool.json`).

**Ohne Auto ausprobieren:** als Anschluss **„Demo (ohne Auto)“** wählen. Dann antwortet ein
simulierter ELM327 mit einem Motor, der Leerlauf, Beschleunigen und Ausrollen im Wechsel fährt, und ein paar Fehlercodes.

### Bluetooth-ELM327 unter Linux

Andi nutzt den ELM327 am USB-Wandler, dafür ist hier nichts nötig. Für einen **Bluetooth-ELM327**
(die üblichen kleinen Stecker, PIN meist `1234` oder `0000`) braucht Linux einen seriellen Anschluss
`/dev/rfcomm0`, den man einmal anlegt:

1. Adapter ans Auto, Zündung an. In den Ubuntu-Einstellungen unter **Bluetooth** den Adapter
   (heißt meist „OBDII“ oder „V-LINK“) koppeln, PIN eingeben.
2. Seine Adresse herausfinden: `bluetoothctl devices` zeigt z. B. `Device 00:1D:A5:68:98:8B OBDII`.
3. Anschluss anlegen (nach jedem Neustart erneut nötig):
   ```
   sudo rfcomm bind 0 00:1D:A5:68:98:8B
   ```
   `rfcomm` gehört zum Paket `bluez`, das bei Ubuntu schon installiert ist. Auf `/dev/rfcomm0`
   darf das Programm danach wie bei USB über die Gruppe `dialout` zugreifen.
4. Im Programm **↻** drücken und `/dev/rfcomm0 – Bluetooth (rfcomm)` wählen. Baud: Auto.

Adapter, die nur „Bluetooth Low Energy“ können (die für iPhones, z. B. „Vgate iCar Pro BLE“),
erscheinen nicht als serieller Anschluss und gehen mit diesem Programm nicht.

### Fehlercodes löschen

Löscht den Fehlerspeicher aller abgasrelevanten Steuergeräte. Dabei gehen auch die
Freeze-Frame-Daten und die Bereitschaftstests (Readiness) verloren; bis die nach einigen Fahrten
wieder durchgelaufen sind, fällt das Auto bei der Abgasuntersuchung durch. Am besten bei
**Motor aus, Zündung an** löschen. Permanente Codes lassen sich grundsätzlich nicht löschen, sie
verschwinden erst, wenn das Steuergerät den Fehler bei späteren Fahrten nicht mehr feststellt.

### Zündaussetzer pro Zylinder

Im Reiter **Zündaussetzer** bei laufendem Motor **Zähler lesen** drücken. Für jeden Zylinder (beim
1.0 TSI drei) und für alle zusammen gibt es eine Kachel:

- **große Zahl:** Aussetzer im aktuellen bzw. zuletzt abgeschlossenen Fahrzyklus (Mode 06, TID 0C),
- **Mittel letzte 10 Fahrten:** gleitender Mittelwert des Steuergeräts (TID 0B),
- **seit …: +N:** wie viele seit dem ersten Lesen dazugekommen sind. „Neu zählen ab jetzt“ setzt das zurück.

Mit **alle 5 s neu lesen** kann man z. B. im Leerlauf oder bei einer Probefahrt zusehen, ob ein
Zylinder hochzählt. Die Live-Werte laufen dabei weiter. Manche Steuergeräte aktualisieren die Zähler
erst am Ende eines Fahrzyklus; dann bleibt „+N“ während der Fahrt bei 0. Liefert das Motorsteuergerät
diese Werte nicht, meldet das Programm „nicht unterstützt“. Technisch: `06A0` (welche MIDs gibt es),
dann `06A1` (alle Zylinder) und `06A2` … `06AD` (Zylinder 1 … 12) an `7E0`.

### Steuergerät: Kennnummern suchen und als Live-Wert speichern

Das Motorsteuergerät kennt viel mehr Messwerte als die genormten OBD-Werte, aber nur unter
herstellerspezifischen Kennnummern (DIDs), die nirgends öffentlich aufgelistet sind. So findet man sie:

1. Motor **kalt**, Zündung an. Im Reiter **Steuergerät** einen Bereich eintragen (Vorschlag `1000`–`2FFF`,
   dauert etwa 5–10 Minuten) und **Suche starten**. Die Live-Werte sind währenddessen pausiert.
   Alle Kennnummern, die antworten, landen in der Liste, mit den gängigen Umrechnungen
   (A−40, A·0,75−48, Kelvin/10, °C/10).
2. Nach einer Fahrt **Treffer neu lesen**. In der Spalte „vorher“ steht dann der alte Wert, so sieht man,
   was sich wie eine Temperatur verändert hat.
3. Zeile auswählen (oder doppelklicken) → **Als Live-Wert hinzufügen …**: Name, Formel und Einheit
   wählen. Der Wert erscheint dann als eigene Kachel bei den Live-Werten und in der CSV-Aufzeichnung.
   Die Liste bleibt gespeichert; unter „Eigene Live-Werte“ lässt sich ein Wert wieder entfernen.

Es wird nur gelesen (UDS-Dienste 22 und 19), am Steuergerät wird nichts verändert oder codiert.

### CSV-Aufzeichnung

**● CSV-Aufzeichnung** fragt nach einem Dateinamen und startet die Live-Werte. Die Datei nutzt
Semikolon und Dezimalkomma, öffnet sich also im deutschen Excel direkt richtig. Eine Zeile pro
Abfragezyklus (am Auto einige pro Sekunde), mit Uhrzeit und Sekunden seit dem Start.

## Wenn es nicht klappt

| Meldung / Problem | Ursache und Abhilfe |
|---|---|
| Kein COM-Port in der Liste | Wandler nicht erkannt. Im Geräte-Manager nachsehen: Steht er mit gelbem Ausrufezeichen da, fehlt der Treiber oder er ist gesperrt (siehe nächste Zeile) |
| Geräte-Manager zeigt **Code 10** oder „PL2303HXA PHASED OUT SINCE 2012“ | Häufigster Grund, warum ein altes OBD-Programm plötzlich nicht mehr läuft: Windows Update hat für einen nachgebauten **Prolific-PL2303**-Chip einen neuen Treiber installiert, der ihn ablehnt. Abhilfe: im Geräte-Manager einen älteren Prolific-Treiber auswählen („Treiber aktualisieren → Auf meinem Computer suchen → Aus einer Liste auswählen“), oder einen Wandler mit FTDI- oder CH340-Chip nehmen (ca. 10 €) |
| „COMx ist belegt“ / „/dev/ttyUSB0 ist belegt“ | Ein anderes Programm (altes OBD-Programm, Arduino IDE, serieller Monitor) hat den Port offen. Schließen und neu verbinden |
| „Auf COMx antwortet kein ELM327“ | Falscher Port, Adapter nicht am Auto (kein Strom), oder eine ungewöhnliche Baudrate |
| Verbunden, aber „Auto antwortet nicht“ | Zündung aus. Sobald das Auto antwortet, wird das Protokoll automatisch erkannt |
| **Linux:** „Keine Berechtigung für /dev/ttyUSB0“ | Benutzer nicht in der Gruppe `dialout`: `sudo usermod -aG dialout $USER`, dann ab- und wieder anmelden. Prüfen mit `groups`, da muss `dialout` stehen |
| **Linux:** Wandler steckt, aber kein `/dev/ttyUSB0` (häufig bei **CH340**-Wandlern unter Ubuntu 22.04 und neuer) | Der Braillezeilen-Dienst `brltty` hält den Chip für eine Braillezeile und schnappt ihn sich. Zu sehen mit `sudo dmesg \| tail`: „brltty … interface claimed“. Abhilfe, wenn keine Braillezeile genutzt wird: `sudo apt remove brltty`, Wandler neu einstecken |
| **Linux:** erstes Verbinden nach dem Einstecken klappt nicht, beim zweiten Mal schon | Der `ModemManager` probiert neue Anschlüsse ein paar Sekunden lang als Modem aus. Kurz warten oder, wenn kein UMTS-Stick genutzt wird: `sudo systemctl disable --now ModemManager` |
| **Linux:** Fenster öffnet sich nicht, „No module named tkinter“ | `sudo apt install python3-tk` |
| Ein Wert bleibt bei „–“ | Das Auto liefert ihn nicht über OBD. Er wird dann nur noch alle 30 s erneut versucht. Im Reiter **Fahrzeug** steht, welche Werte das Auto kennt |

Im Reiter **Terminal** steht die komplette Kommunikation mit dem Adapter. Mit **Speichern …**
lässt sie sich als Textdatei ablegen, z. B. um sie hier ins Projekt zu stellen.

## Grenzen

- Gelesen wird nur, was über **OBD-II** geht, plus Fehlerspeicher und Kennnummern des **Motorsteuergeräts** (UDS).
  Fehlerspeicher von Airbag, ABS, Komfortelektronik usw. und Codierungen/Anpassungen brauchen
  herstellerspezifische Diagnose (bei VW/Skoda z. B. VCDS oder OBDeleven).
- Die Beschreibungen der Fehlercodes gibt es nur für häufige genormte Codes und ohne Gewähr.
  Bei anderen Codes steht der Bereich (z. B. „Antrieb: Zündung, Zündaussetzer“ oder „herstellerspezifisch“).

## Technik

Ablauf wie in `OBD.ino`: `ATZ`, `ATE0`, `ATL0`, `ATS0`, `ATH0`, `ATSP0`, `ATAT1`, dann `0100`
(startet die automatische Protokollsuche) und `ATDPN`. Live-Werte gehen per `ATSH7E0` direkt an das
Motorsteuergerät, Fehlercodes per `ATSH7DF` als Rundruf an alle. Formeln:

| Wert | Abfrage | Formel |
|---|---|---|
| Drehzahl | 010C | (A·256+B)/4 |
| Ladedruck | 0187 (falls vorhanden) bzw. 010B, minus 0133 | Saugrohrdruck − Umgebungsdruck, in bar |
| Öltemperatur | 22 11BD an 7E0, sonst 015C | (A·256+B)/10 − 273,1 bzw. A − 40 |
| Kühlwasser / Ansaugluft | 0105 / 010F | A − 40 |
| Katalysator | 013C | (A·256+B)/10 − 40 |
| Zündwinkel | 010E | A/2 − 64 |
| Batterie | ATRV | misst der ELM327 selbst |
| Geschwindigkeit / Last / Drosselklappe | 010D / 0104 / 0111 | A bzw. A·100/255 |

| Datei | Inhalt |
|---|---|
| `obd_tool.py` | Fenster (Tkinter) und Hintergrund-Thread für die Kommunikation |
| `elm327.py` | serieller Anschluss (COM-Port bzw. /dev/tty…), Baudratensuche, ELM327-Befehle, Fehlercodes, Fahrzeugdaten |
| `live.py` | Live-Werte mit Abfrageintervallen und Formeln |
| `obd_decode.py` | Auswertung der Antworten (auch Multi-Frame), Fehlercode- und PID-Texte |
| `simulator.py` | Simulierter ELM327 für Demo-Modus und Tests |
| `tests/test_obd.py` | Tests ohne Auto: `py -m unittest discover tests` (Linux: `python3 -m unittest discover tests`) |
| `start.bat` | Windows: startet das Programm und installiert beim ersten Mal `pyserial` |
| `start.sh` | Linux: prüft Pakete und `dialout`-Gruppe, startet das Programm; `--desktop` legt einen Menüeintrag an |
