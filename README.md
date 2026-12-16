# FARID-ESP32

**An autonomous GNSS timing, navigation and LoRa communications instrument for the ESP32-S3.**

FARID combines a stationary network time server and wireless LoRa gateway with a portable navigation, astronomy and communications device. It is designed to remain useful without internet access, cellular service, cloud infrastructure or a dedicated smartphone application.

Firmware documented here: **v0.31.0** · MicroPython · Heltec WiFi LoRa 32

## Operating modes

| Mode | Connectivity | Main functions |
| --- | --- | --- |
| Stationary (home or office) | Wi-Fi station (STA), shared access point | GNSS-referenced NTP server, wireless LoRa gateway, browser-based status and messaging |
| Mobile, autonomous | Wi-Fi off | OLED time and position, astronomical information, RAM track logging, LoRa reception, reduced power consumption |
| Mobile, interactive | Device-hosted WPA2 access point (AP) | The same autonomous functions, plus smartphone access to status, track data and LoRa messaging through a browser |

The smartphone is an optional terminal, not a dependency. Connect it to the same local network in stationary mode, or directly to FARID's access point in the field. No internet connection or app installation is required.

### Automatic mobility and power management

When operating as a Wi-Fi station, FARID can learn its home position from a fresh GNSS fix, or use a configured home position. After losing Wi-Fi connectivity and confirming that it is outside the configured home radius, it automatically disables Wi-Fi. On returning within the radius, it attempts to restore station mode.

AP mode is always selected manually. A manual Wi-Fi OFF or AP selection overrides automatic return behaviour.

The firmware adjusts CPU frequency and OLED timeout according to its Wi-Fi role and measured battery voltage. Mobile and AP modes use an 80 MHz CPU target and a 60-second display timeout. STA mode uses a 300-second timeout and targets 160 MHz when measured battery voltage is at least 4.1 V, otherwise 80 MHz.

## Features

- GNSS-derived UTC, PPS-assisted virtual clock, oscillator correction and holdover; NMEA-only timing is available without PPS.
- NTP, Daytime and Time protocol services on the local network.
- Raw SX1262 LoRa reception and transmission, independent TX/RX channels, configurable spreading factor, bandwidth, coding rate, address and network ID.
- Waveshare USB-to-LoRa-HF-compatible stream framing; this is raw LoRa, not LoRaWAN.
- Optional AES-SIV authenticated encryption for text messages and position beacons, using a pre-shared key and HKDF-SHA256.
- GNSS position, altitude, satellite information and Earth-centred ECEF/ECI coordinates.
- Solar and lunar position, rise/set events and lunar phase calculations.
- Minute-averaged track logging using compact 16-byte RAM records, explicit CSV persistence and HTTP export.
- OLED information pages and a single-button action menu.
- Browser-based messaging, configuration, JSON status and diagnostics.
- Independent GNSS and NTP workers (experimental, enabled by default), with a cooperative fallback selected in configuration.

## Hardware and software

| Board profile | GNSS | Radio |
| --- | --- | --- |
| V3 | Optional external 3.3 V UART GNSS | SX1262 |
| V3.1 | Optional external 3.3 V UART GNSS | SX1262 |
| V3.2 | Optional external 3.3 V UART GNSS | SX1262 |
| V4.3 | GNSS enabled by default (RX39, TX38, PPS41) | SX1262 with FEM |

Select the actual PCB revision in `config.py` before installation. The firmware does not infer the board revision from the ESP32 chip ID. The supplied configuration selects V4.3.

Requirements:

- Compatible ESP32-S3 MicroPython firmware with networking, machine peripherals, threading (when enabled), framebuf and cryptolib.
- SSD1306 MicroPython driver (`ssd1306.py` or a firmware build that includes it) for the 128 × 64 OLED.
- A GNSS receiver for satellite-derived time and position, and appropriate GNSS and LoRa antennas.
- A suitable battery or USB power supply.

The exact MicroPython build and hardware calibration must be validated on the target board.

## Installation

1. Install a compatible MicroPython build on the ESP32-S3.
2. Select the board profile and verify GNSS wiring, antenna and RF settings in `config.py`.
3. Configure the local Wi-Fi credentials if network functionality is desired. Set a strong beacon/message PSK if encrypted LoRa communication is required.
4. Copy the project Python modules to the root of the device filesystem using a MicroPython-compatible tool (for example, mpremote or Thonny). Install the SSD1306 driver if it is not already available.
5. Reset the device. `main.py` starts the application.

Example configuration (replace placeholders locally; do not commit real credentials):

```python
BOARD = 'V4.3'
WIFI_SSID = 'YOUR_NETWORK'
WIFI_PASSWORD = 'YOUR_WPA2_PASSWORD'
HOME_POSITION = None  # Learn the first fresh fix while connected
HOME_RADIUS_M = 100
POSITION_BEACON_INTERVAL = 0  # Automatic beacons disabled
POSITION_BEACON_PSK = ''      # Set a strong shared secret for encryption
```

With the supplied empty SSID, Wi-Fi starts disabled. Leave the IP, netmask and gateway empty for DHCP. AP mode requires a WPA2 passphrase of 8–63 bytes and reuses the configured SSID and password; its default address is `192.168.4.1` unless a static address is configured.

The browser configuration page can save supported overrides to `/frd-settings.json` on the device. Restart to apply saved changes. Hardware parameters, calibration, ports and paths remain in `config.py`.

## Using FARID

### On-device controls

A short USER-button press advances the information page. A long press (more than two seconds) opens the action menu. In the menu, short presses move through actions and a long press selects one.

Available actions depend on the hardware and current state: send a position beacon, enable Wi-Fi AP or STA, disable Wi-Fi, GNSS standby/resume on supported hardware, save tracking, and power off with or without saving.

### Network services

| Service | Protocol / default port | Purpose |
| --- | --- | --- |
| HTTP | TCP 80 | Browser UI, configuration, messaging, JSON and track export |
| LoRa terminal | TCP 23 | Bidirectional raw LoRa messaging |
| GNSS bridge | TCP 2947 | NMEA stream and printable receiver commands, when GNSS UART is available |
| NTP | UDP 123 | GNSS-referenced time |
| Daytime | TCP/UDP 13 | Text time service |
| Time | TCP/UDP 37 | Binary time service |

Open `http://<device-ip>/` from a browser connected to the same trusted network. In mobile AP mode, connect to FARID's Wi-Fi network and open `http://192.168.4.1/` (or its configured static address).

### HTTP interfaces

| HTML path | JSON/CSV path | Purpose |
| --- | --- | --- |
| `/`, `/time` | `/time.json` | UTC clock (unavailable until first GNSS reference) |
| `/time_stat` | `/time_stat.json` | Source, reference age, latency, jitter and NTP quality |
| `/sys_stat` | `/sys_stat.json` | Battery, uptime, CPU frequency, IP, MCU temperature, memory |
| `/sys_stat_2` | `/sys_stat_2.json` | Hardware, CPU, OS, firmware version, SSID |
| `/sys_log` | `/sys_log.json` | Event log |
| `/lora` | `/lora.json` | Received messages |
| `/lora_stat` | `/lora_stat.json` | Radio and beacon status |
| `/nav` | `/nav.json` | Latitude, longitude, altitude and live velocity |
| `/nav_ecef` | `/nav_ecef.json` | ECEF position and speed |
| `/nav_eci` | `/nav_eci.json` | ECI position and speed |
| `/nav_stat` | `/nav_stat.json` | Fix quality and satellite counts |
| `/nav_sky` | `/nav_sky.json` | Satellite sky view |
| `/nav_track` | `/nav_track.csv` | Latest six completed track records; full CSV download (`/nav_track.cvs` alias) |
| `/astro_sun` | `/astro_sun.json` | Solar position and events |
| `/astro_moon` | `/astro_moon.json` | Lunar position, events and phase |
| `/lora_send` | — | HTML LoRa messaging form |
| `/config` | — | HTML configuration form |
| — | `/gnss.json` | Detailed receiver diagnostics |
| — | `/sys_perf.json` | Performance counters |

A successful send request indicates that transmission started, not that a remote receiver delivered or acknowledged the message.

### Track recording

The RAM ring buffer records one averaged GNSS position per minute when valid data is available. The configured maximum is 16,384 points (about 11.4 days at one point per minute), reduced automatically according to available heap. Old records are overwritten when the buffer fills.

Select **SAVE TRACKING** or **POWER OFF → YES** to append pending records to the persistent CSV archive (default `/track.csv`). Unsaved RAM records are lost on an unexpected reset or power failure.

## Security and RF operation

FARID is designed for **trusted local networks**: physically controlled infrastructure or WPA2-protected networks with trusted participants. HTTP and TCP services intentionally do not implement individual user accounts or TLS. Any connected client may access instrument data and use enabled command interfaces. Do not expose these services to the public internet or an untrusted LAN.

Optional AES-SIV encryption protects LoRa message contents and provides payload authentication. It does not provide replay prevention, authenticate the outer radio address/network headers, or conceal radio metadata. Use a strong shared secret; encryption is optional and is separate from Wi-Fi security.

The default RF configuration uses 868 MHz (channel 18), SF7, 125 kHz bandwidth, coding rate 4/5 and nominal 14 dBm output. Supported nominal power ranges depend on the board: −9 to +22 dBm for the bare radio and approximately +4 to +28 dBm for the FEM profile. Actual output and radiated power depend on hardware, antenna and feed losses.

**The firmware does not automatically enforce regulatory ERP/EIRP or duty-cycle limits.** Verify the permitted frequency, power, antenna and airtime for your location and application before transmitting. Set `LORA_TX_ENABLED = False` for receive-only operation.

## Source layout

| Modules | Responsibility |
| --- | --- |
| `main.py`, `app.py`, `config.py` | Entry point, orchestration, configuration |
| `hardware.py`, `power.py`, `mobile.py` | Board profiles, power model, mobility |
| `gnss.py`, `gnss_data.py`, `ppsclock.py`, `timebase.py`, `clock_precision.py`, `clocksvc.py` | GNSS, UTC clock and time protocols |
| `workers.py`, `sync.py`, `scheduler.py`, `acquisition.py` | Workers, synchronization and scheduling |
| `radio.py`, `rfparams.py`, `loraframe.py`, `beacon.py`, `siv.py` | Radio, framing, beacons and encryption |
| `position.py`, `astronomy.py`, `store.py` | Position, astronomy and track storage |
| `net.py`, `webui.py`, `webconfig.py`, `statusapi.py`, `pages.py` | Network services and HTTP interfaces |
| `button.py`, `ui.py`, `typography.py`, `ramlog.py`, `sysstat.py` | Local UI, logging and diagnostics |

## Timing and development notes

On the V4.3 onboard L76K, `GPS_AUTO_BAUD` defaults to enabled and `GPS_BAUD` is the requested baud (115200 in the example configuration). Startup and standby resume probe the target, factory 9600 and previous baud using checksummed GNSS sentences. If necessary, the firmware sends `PCAS01,5` (or the configured supported rate) with checksum and CR/LF, then verifies reception at the new speed. A failed transition falls back to a verified rate if available; a silent receiver leaves the UART at factory baud for late output. Probes are bounded and do not feed UTC observations. The active baud is used for both UART backlog and sentence serialization compensation, and a speed change invalidates PPS-derived NMEA latency calibration. `/time_stat.json` reports `gps_baud` and `gps_uart`. Existing configurations with `GPS_BAUD = 9600` must select 115200 explicitly. External GNSS modules keep their configured baud unless PCAS01 auto-negotiation is explicitly enabled. No receiver flash-save command is sent.

FARID resets the RTC to 2000-01-01 on startup and leaves virtual UTC unavailable until a dated NMEA reference arrives. NMEA timing compensates for UART serialization and manual calibration; a dated RMC/ZDA alone can initialize the display, but only the configured first GGA paired with a date provides qualified NMEA timing. Qualified PPS measurements calibrate additional latency with a scalar Kalman filter, retained for NMEA fallback. The filter predicts growing calibration uncertainty during PPS outages and rejected latency outliers do not inflate its measurement-noise estimate.

The clock uses separate scalar random-walk Kalman estimators for relative phase (microseconds) and oscillator correction (ppm). Frequency observations use non-overlapping, qualified same-source baselines of at least 60 seconds; the rate no longer averages corrections over total uptime. The phase filter keeps integer UTC and monotonic anchors, models observation noise using source-specific timing differences, and derives root dispersion from three posterior phase standard deviations plus reference uncertainty (three predicted standard deviations of the learned NMEA latency, zero additional allowance for PPS). Fixed PPS/NMEA dispersion floors and warm-up penalties are removed. The observation-noise priors decay exponentially with accepted measurements; measured clock precision is the lower bound. Before the first PPS calibration, NMEA retains a broad absolute-delay prior (approximately 250 ms at three sigma), because NMEA alone cannot identify its constant delay. After calibration that prior is replaced by the estimated latency covariance, which grows during PPS outages. These statistical estimates are not proven absolute UTC error bounds: a constant deferred PPS callback delay or other systematic bias still requires independent validation. Phase and frequency covariance is not tracked by the scalar approximation. The former `SMOOTHING` setting is removed; old local configurations containing it are ignored. Both PPS and NMEA observations update one shared phase Kalman state using independent measurement-noise histories. Each gain is computed from predicted covariance and source-specific measurement variance, with no fixed smoothing coefficient. Ordinary PPS/NMEA transitions and reference gaps do not force a phase step; initial acquisition and gross discontinuities (>250 ms) still re-anchor UTC. A source transition includes the prior source's systematic uncertainty allowance in the prediction so a better reference can correct a previous bias. Process/measurement tuning constants are in `timebase.py`, and per-source gains, innovations, corrections, posterior uncertainty and transition counts are reported under `kalman` in `/time_stat.json`.

At startup `clock_precision.py` benchmarks the actual monotonic `ticks_us` clock at 80, 160 and 240 MHz (and reports optional `ticks_ns` if exposed by the port). It restores the original CPU frequency and advertises the worst successfully measured NTP precision exponent across speeds, or -15 if none is measurable. The estimate uses the minimum positive inter-read delta, p95 spacing and approximate net read cost; it includes interpreter overhead and does not measure UTC accuracy. `/time_stat.json` includes `clock_precision`, `kalman` and `latency_kalman` diagnostics, including posterior uncertainty, measurement noise, frequency window, filter gains and calibration age. `latency_calibrated` and `latency_calibration_sigma_us` also report the calibration state and uncertainty before the first PPS observation; the Kalman diagnostics break reference dispersion into phase, reference uncertainty and precision bound. NTP timestamp generation still uses a single immutable integer clock snapshot; dispersion grows with reference age at at least 15 ppm. Unqualified or stale references are not served as synchronized NTP. PPS capture uses scheduled MicroPython GPIO callbacks; timing, holdover, RF output, power consumption and long-duration reliability require target-hardware measurement.

Host-side regression tests: `python -m unittest discover -s tests -v` from the repository root. Tests cover clock transitions, NTP packets, named HTTP routes and recent track history; they do not measure target-board timing.

Threaded I/O is experimental; set `THREADED_IO = False` for the cooperative baseline. The firmware is an ongoing engineering project, not a certified timing or safety-critical navigation instrument.

## Design philosophy

**Autonomy first. Connectivity when useful. Standard interfaces instead of mandatory apps.**

FARID combines everyday stationary utility with portable, infrastructure-independent operation in one instrument.
