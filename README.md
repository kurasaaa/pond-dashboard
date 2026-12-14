# Fish Pond IoT Monitor

## Project Overview
An automated fish pond monitor and controller. An Arduino reads water sensors, runs the control logic (pumps, aerator, feeder) and reports over serial to an ESP8266, which relays the data to an MQTT broker (HiveMQ). A web dashboard (`index.html`, hosted on GitHub Pages) subscribes to the broker to show live readings and send commands.

Live dashboard: https://kurasaaa.github.io/pond-dashboard/

## Engineering Background
_Not documented in the project files._ (Design drawings are in `FILES/`.)

## Components and Hardware
| Part | Purpose (from code) |
|---|---|
| Arduino (board model not documented) | Sensor reading, control logic, feeder state machine |
| ESP8266 | Wi-Fi/MQTT bridge, NTP time source, setup portal |
| DS18B20 temperature sensor (OneWire) | Water temperature |
| Analog pH sensor | pH |
| Analog turbidity sensor | Turbidity (NTU, stepped table) |
| Analog TDS sensor | Total dissolved solids (ppm) |
| Ultrasonic distance sensor (TRIG/ECHO) | Water level |
| Servo | Feeder gate |
| 3 relays (active LOW) | Outlet pump, inlet pump, aerator |
| Push button on ESP8266 GPIO0 | 3 s hold reopens the setup portal |

Part model numbers and electrical specs: _Not documented in the project files._

## Software and Technologies
Arduino C++ (OneWire, DallasTemperature, Servo, ArduinoJson 7, SoftwareSerial); ESP8266 (WiFiManager, LittleFS, PubSubClient, NTPClient, BearSSL); MQTT over TLS (HiveMQ Cloud); dashboard in HTML/JavaScript using MQTT over WebSocket.

## System Architecture
```mermaid
flowchart LR
  S[Sensors] --> A[Arduino]
  A -->|relays| P[Pumps / Aerator]
  A -->|servo| F[Feeder]
  A <-->|JSON, SoftwareSerial 9600| E[ESP8266]
  E <-->|MQTT TLS 8883| B[(HiveMQ broker)]
  B <-->|MQTT WebSocket| D[Web dashboard]
  N[NTP pool.ntp.org] --> E
```

## Working Principle
1. Every 3 s the Arduino reads temperature, pH, turbidity and TDS; every 1 s it reads the ultrasonic level.
2. Every 5 s it sends one JSON line (`temp, ph, turb, tds, waterDist, pondFull, pumpOut, pumpIn, aer, feed, auto*, feedTimes`) to the ESP8266.
3. The ESP8266 publishes it to `pond/sensors`; it publishes `online`/`offline` (last will) on `pond/status`.
4. The dashboard publishes commands to `pond/control`; the ESP8266 forwards them verbatim to the Arduino.
5. The ESP8266 gets time from NTP (UTC+8, offset 28800 s) and sends `hour`/`minute` to the Arduino whenever the minute changes; the Arduino checks the feed schedule at that moment.
6. Each actuator runs automatically unless a manual command disables its auto flag.

## Circuit Connections and Pin Configuration
Arduino:
| Function | Pin |
|---|---|
| DS18B20 | D8 |
| pH | A0 |
| Turbidity | A1 |
| TDS | A2 |
| Pump out relay | D5 |
| Pump in relay | D4 |
| Aerator relay | D7 |
| Servo | D6 |
| Ultrasonic TRIG / ECHO | D12 / D13 |
| SoftwareSerial RX / TX (to ESP) | D10 / D11 |

ESP8266: SoftwareSerial RX = GPIO4, TX = GPIO5 (to Arduino); reset button = GPIO0 (INPUT_PULLUP). Wiring between boards (level shifting etc.): _Not documented in the project files._

## Control Logic and Algorithms
Default thresholds (all adjustable by MQTT command): pH 6.5-8.5, temperature 25-30 C, turbidity max 10 NTU, TDS max 500 ppm.

- **pH:** `pH = -6.23252 * V + 22.76862` (V from 10-bit ADC at 5 V).
- **TDS:** average of 30 samples, temperature compensated with `1 + 0.02*(T-25)`, then `(133.42 V^3 - 255.86 V^2 + 857.39 V) * 0.5`.
- **Turbidity:** voltage mapped to NTU by a step table (e.g. below 2.5 V = 3000 NTU, 4.4 V and above = 0).
- **Water level:** distance = echo time x 0.0343 / 2. Latched with hysteresis: full at <= 10 cm, not full at >= 25 cm, overflow at <= 5 cm (cleared above 10 cm). Level is "unknown" after 5 s without a valid echo.
- **Pump out:** ON if pH, turbidity or TDS is bad, or overflowing.
- **Pump in:** ON only if level is known and not overflowing, and (quality bad or pond not full).
- **Aerator:** ON at night (22:00-06:00), or temperature > 29 C, or bad turbidity/TDS.
- **Feeder:** default times 06:00, 12:00, 17:00 (up to 6, adjustable). Skipped if turbidity > 10 NTU. Non-blocking servo state machine IDLE -> OPENING -> HOLDING (2000 ms) -> CLOSING, servo 180 (closed) to 0 (open), 4 ms/degree.

```cpp
bool qualityBad = badPH || badTurb || badTDS;
setPumpOut(qualityBad || overflowing);
```

## Installation and Setup
1. Install the libraries listed above in the Arduino IDE; flash `fish_pond_arduino/fish_pond_arduino.ino` to the Arduino and `fish_pond_esp32/fish_pond_esp8266/fish_pond_esp8266.ino` to the ESP8266.
2. In the ESP8266 sketch set `SETUP_AP_PASSWORD` (placeholder `CHANGE_ME_SETUP_PW`).
3. On first boot join the `FishPond_Setup` Wi-Fi network, then enter Wi-Fi and the MQTT broker host, TLS port (8883), username and password in the portal. They are stored on the ESP8266 in LittleFS (`/config.json`), not in the source.
4. Holding the GPIO0 button for 3 s erases the saved settings and reopens the portal.
5. The dashboard (`index.html`) holds the HiveMQ WebSocket connection settings in its script; use your own broker credentials.

## Testing and Validation
_No test procedures or results are documented in the project files._

## Limitations and Future Improvements
- The ESP8266 skips TLS certificate validation (`setInsecure()`), noted in code as acceptable for a hobby project.
- The dashboard is static and carries its broker settings client-side.
- Turbidity uses a coarse step table rather than a calibrated curve.

## Repository Structure
```
index.html                     web dashboard (GitHub Pages)
fish_pond_arduino/             Arduino controller firmware
fish_pond_esp32/fish_pond_esp8266/   ESP8266 MQTT bridge firmware
FILES/external_design.png      design image
FILES/internal_design.png      design image
```
