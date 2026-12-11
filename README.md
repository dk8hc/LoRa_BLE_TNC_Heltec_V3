# LoRa APRS BLE-KISS TNC

## Deutsch

Arduino-Sketch für ein Heltec WiFi LoRa 32 V3 beziehungsweise ein kompatibles ESP32-S3/SX1262-Board. Die Firmware verbindet BLE-KISS, LoRa APRS, OLED, Akkuanzeige und einen GPS-Empfänger ATGM336H.

### Arduino IDE

- Zielboard: **Heltec WiFi LoRa 32 (V3)**, USB CDC beim Booten aktiviert.
- ESP32-Boardpaket: **4.0.0**.
- Bibliotheken: **RadioLib**, **Adafruit GFX Library**, **Adafruit SSD1306**.
- BLE und `Preferences` kommen aus dem ESP32-Arduino-Core.
- Sketch: [`outputs/LoRaAPRS_BLE_KISS_TNC.ino`](outputs/LoRaAPRS_BLE_KISS_TNC.ino).

### Anschlüsse

| Funktion | GPIO |
|---|---:|
| GPS TX → ESP32 UART1 RX | 4 |
| GPS RX ← ESP32 UART1 TX (optional) | 5 |
| GPS UART | 9600 Baud, 8N1 |
| PRG-Taste | 0 |
| OLED SDA / SCL / Reset | 17 / 18 / 21 |
| LoRa SX1262 CS / DIO1 / Reset / Busy | 8 / 14 / 12 / 13 |

GPS-Modul und Board benötigen eine gemeinsame Masse. Der GPS-TX-Ausgang wird mit GPIO4 verbunden; GPS-RX an GPIO5 ist nur für optionale Daten vom ESP32 zum GPS nötig.

### Funk- und Trackerbetrieb

- LoRa: 433,775 MHz, SF12, BW 125 kHz, CR 4/5, CRC an, 10 dBm.
- GPS-Positionsbaken nutzen `N0CALL-15`, APRS-Personensymbol `/[` und den Pfad `APZ8HC,WIDE1-1` (über die Befehle konfigurierbar).
- SmartBeaconing: langsam 15 min unter 15 km/h; schnell 60 s ab 60 km/h. Dazwischen gelten die Stützpunkte 15 km/h → 900 s, 20 → 180 s, 30 → 120 s, 45 → 80 s und 60 → 60 s. Eine erkannte Kursänderung kann nach der Turn-Time von 20 s eine zusätzliche Bake auslösen; Turn-Winkel 66°, Slope 255.
- Der Positionsbericht überträgt keinen Kurs, keine Geschwindigkeit und keine Höhe. Geschwindigkeit wird intern für SmartBeaconing verwendet und auf Displayseite 3 angezeigt.
- Das Statuspaket wird beim Aktivieren, nach einem Neustart mit gespeichertem Tracker-On und anschließend nach jeweils zehn Positionsbaken gesendet.
- APRS-Nachrichten werden nur verarbeitet, wenn Empfänger und Absender denselben Rufzeichenstamm wie der Tracker `N0CALL` haben; die SSID darf abweichen. Damit wird zum Beispiel eine Nachricht von `N0CALL-8` an `N0CALL-15` verarbeitet, eine Nachricht von `DN4HC-5` dagegen ignoriert. Nachrichten mit Message-ID erhalten ein Standard-ACK. Auf `Position` antwortet der Tracker mit Koordinaten, Kurs und Geschwindigkeit; auf `Status` mit Position, Akkuspannung und Prozentwert. Eine ACK-Bestätigung ist nur möglich, wenn die eingehende Nachricht eine Message-ID enthält.
- Der Trackerstatus (On/Off), Rufzeichen, Beacontext und Statustext werden im nichtflüchtigen ESP32-Speicher gespeichert.

### Display und PRG-Taste

Kurzer Druck wechselt durch Status, Akku, GPS, LoRa-Tracker und Shutdown. Auf Seite 4 schaltet ein fünfsekündiger Druck den Tracker um. Auf Seite 5 führt ein fünfsekündiger Druck in Deep Sleep; zum Aufwecken ist ein Reset erforderlich.

### Serielle Konsole

Öffne den seriellen Monitor mit **115200 Baud** und sende Befehle mit Zeilenende:

| Befehl | Funktion |
|---|---|
| `gps` | GPS-Fix, Position, UTC und UART-Diagnose |
| `gpsraw` | Letzten empfangenen NMEA-Satz anzeigen |
| `status` | Ein Statuspaket manuell senden |
| `beacon` | Eine aktuelle Positionsbake mit gespeichertem Beacontext senden |
| `Call=N0CALL-15` | Rufzeichen setzen und speichern |
| `Beacontext=Chris, H44, $volt, $prozent` | Beacontext setzen und speichern |
| `Statustext=LoRa HeltecV3 Tracker mit BLE TNC` | Statustext setzen und speichern |

Die Schlüssel werden ohne Beachtung der Groß-/Kleinschreibung erkannt. Rufzeichen müssen als `CALL` oder `CALL-SSID` eingegeben werden; die Basis darf höchstens sechs alphanumerische Zeichen und die SSID muss 0–15 sein. Der Beacontext darf bis zu 128, der Statustext bis zu 62 druckbare ASCII-Zeichen enthalten.

`beacon` benötigt einen aktuellen GPS-Fix und ein betriebsbereites LoRa-Modul. Der Befehl sendet genau eine Positionsbake und schaltet den Tracker nicht ein oder aus.

Platzhalter werden beim Senden aufgelöst:

- `$volt` → Spannung mit drei Nachkommastellen und `V`, zum Beispiel `4.087V`.
- `$prozent` → dreistelliger Prozentwert, zum Beispiel `087%`.
- Nicht eingetragene Platzhalter werden nicht ergänzt. Wird kein Akku erkannt, wird ein eingetragener Platzhalter zu `N/A`.
- Nach einer Änderung mit `Statustext=` kann `status` den neuen Statustext sofort senden.

Beispiele für selektive Werte: `Beacontext=Akku $volt` sendet nur die Spannung; `Statustext=Akku $prozent` sendet nur den Prozentwert.

Beispiel für einen Positionsbericht:

```text
N0CALL-15>APZ8HC,WIDE1-1:=5245.59N/00932.82E/[Chris, H44, 4.087V, 087%
```

### Disclaimer 

Dieses Projekt wurde mit Hilfe der Codex Anwendung von ChatGPT erstellt, es kann fehler enthalten oder nicht funktionieren, die Benutzung erfolgt auf eigene Gefahr!

## English

Arduino sketch for a Heltec WiFi LoRa 32 V3 or compatible ESP32-S3/SX1262 board. Firmware features BLE KISS, LoRa APRS, OLED, battery display, and an ATGM336H GPS receiver.

### Arduino IDE

- Target board: **Heltec WiFi LoRa 32 (V3)**, USB CDC on boot enabled.
- ESP32 board package: **4.0.0**.
- Libraries: **RadioLib**, **Adafruit GFX Library**, **Adafruit SSD1306**.
- BLE and `Preferences` are provided by the ESP32 Arduino core.
- Sketch: [`outputs/LoRaAPRS_BLE_KISS_TNC.ino`](outputs/LoRaAPRS_BLE_KISS_TNC.ino).

### Connections

| Function | GPIO |
|---|---:|
| GPS TX → ESP32 UART1 RX | 4 |
| GPS RX ← ESP32 UART1 TX (optional) | 5 |
| GPS UART | 9600 baud, 8N1 |
| PRG button | 0 |
| OLED SDA / SCL / Reset | 17 / 18 / 21 |
| LoRa SX1262 CS / DIO1 / Reset / Busy | 8 / 14 / 12 / 13 |

Connect GPS ground to board ground. Connect GPS TX to GPIO4; GPS RX on GPIO5 is only needed for optional ESP32-to-GPS data.

### Radio and tracker behavior

- LoRa: 433.775 MHz, SF12, 125 kHz bandwidth, CR 4/5, CRC enabled, 10 dBm.
- GPS position beacons use `N0CALL-15`, the APRS person symbol `/[`, and path `APZ8HC,WIDE1-1` (configurable through serial commands).
- SmartBeaconing: slow rate 15 min below 15 km/h; fast rate 60 s from 60 km/h. Between them, the rate points are 15 km/h → 900 s, 20 → 180 s, 30 → 120 s, 45 → 80 s, and 60 → 60 s. A detected turn can trigger an additional beacon after the 20 s turn time; turn angle 66°, slope 255.
- Position reports do not transmit course, speed, or altitude. Speed is used internally for SmartBeaconing and shown on display page 3.
- The status packet is sent when tracking is enabled, after reboot if tracking was saved as On, and then after every ten position beacons.
- APRS messages are processed only when both the recipient and sender have the same callsign base as tracker `N0CALL`; SSIDs may differ. For example, a message from `N0CALL-8` to `N0CALL-15` is processed, while a message from `DN4HC-5` is ignored. Messages with an ID receive a standard APRS ACK. `Position` replies with coordinates, course, and speed; `Status` replies with position, battery voltage, and percentage. An ACK can only be sent when the incoming message has an ID.
- Tracker On/Off state, callsign, beacon text, and status text are stored in nonvolatile ESP32 memory.

### Display and PRG button

Short presses cycle through status, battery, GPS, LoRa Tracker, and Shutdown pages. On page 4, hold PRG for five seconds to toggle tracking. On page 5, hold PRG for five seconds to enter deep sleep; reset is required to wake the board.

### Serial console

Open the serial monitor at **115200 baud** and send commands terminated by a newline:

| Command | Function |
|---|---|
| `gps` | GPS fix, position, UTC, and UART diagnostics |
| `gpsraw` | Show the last received NMEA sentence |
| `status` | Manually transmit a status packet |
| `beacon` | Send one current position beacon with the saved beacon text |
| `Call=N0CALL-15` | Set and save the callsign |
| `Beacontext=Chris, H44, $volt, $prozent` | Set and save the beacon text |
| `Statustext=LoRa HeltecV3 Tracker mit BLE TNC` | Set and save the status text |

Command keys are case-insensitive. Enter callsigns as `CALL` or `CALL-SSID`; the base call may contain up to six alphanumeric characters and SSID must be 0–15. The beacon text accepts up to 128 printable ASCII characters; the status text accepts up to 62.

`beacon` requires a current GPS fix and a ready LoRa radio. It sends one position beacon and does not toggle tracking.

Placeholders are expanded when transmitting:

- `$volt` → voltage to three decimal places followed by `V`, for example `4.087V`.
- `$prozent` → three-digit percentage, for example `087%`.
- Unspecified placeholders are not added. If no battery is detected, a configured placeholder expands to `N/A`.
- After changing `Statustext=`, use `status` to transmit the new status text immediately.

Examples for selecting values: `Beacontext=Battery $volt` sends voltage only; `Statustext=Battery $prozent` sends percentage only.

Example position report:

```text
N0CALL-15>APZ8HC,WIDE1-1:=5245.59N/00932.82E/[Chris, H44, 4.087V, 087%
```

### Disclaimer

This project was created with the assistance of the ChatGPT Codex application. It may contain errors or may not work as expected. Use it at your own risk.
