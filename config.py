# Select the actual PCB revision before installation. V3 = original V3.
BOARD = 'V4.3'  # V3, V3.1, V3.2, V4.3
# V3 has no onboard GNSS. Uncomment for a connected 3.3V UART GNSS module:
# GPS_ENABLED = True
# GPS_RX_PIN = 4   # GNSS TX -> ESP32 RX
# GPS_TX_PIN = 5   # GNSS RX <- ESP32 TX
# GPS_PPS_PIN = 6  # optional PPS output -> ESP32
# GPS_CONSTELLATIONS = None  # V3 default; 7 for Quectel L76K only
# V4.3 uses its original GNSS wiring by default.
WIFI_SSID = ''
WIFI_PASSWORD = None  # Set your WPA password here; None attempts an open network.
IP = ''  # set static IPv4 or leave IP/NETMASK/GATEWAY empty for DHCP
NETMASK = ''
GATEWAY = ''
DNS = ''
# L76K starts at 9600; detect its current speed and request 115200.
# External GNSS on V3 retains fixed 9600 unless explicitly configured.
GPS_BAUD = 115200 if BOARD == 'V4.3' else 9600
GPS_AUTO_BAUD = BOARD == 'V4.3'  # PCAS01 only for compatible CASIC receivers
GPS_TIME_CALIBRATION_MS = 0  # signed receiver delay before PPS calibration; learned latency supersedes it
LORA_PORT = 23
# Waveshare USB-to-LoRa-HF compatible settings (raw LoRa, stream mode).
LORA_SF = 7       # AT+SF: 7..12
LORA_BW = 0       # AT+BW: 0=125, 1=250, 2=500 kHz
LORA_CR = 1       # AT+CR: 1=4/5, 2=4/6, 3=4/7, 4=4/8
LORA_PWR = 14     # Default nominal connector dBm; -9..22 bare, ~4..28 FEM
LORA_NETID = 0    # 0..255, default TX and display reference
LORA_ADDR = 0     # 0..65535, default TX and display reference
LORA_TXCH = 18    # AT+TXCH: 0..80 = 850..930 MHz
LORA_RXCH = 18    # AT+RXCH: 0..80 = 850..930 MHz
LORA_FREQ = 0     # Legacy shared frequency (Hz); 0 uses independent channels.
# Board RF tuning guard, not a TX authorization. Widen only for confirmed hardware.
LORA_RF_MIN_HZ = 863_000_000
LORA_RF_MAX_HZ = 870_000_000
LORA_TX_ENABLED = True  # No automatic duty-cycle/ERP cap; operator responsible for compliance.
LORA_ANTENNA_GAIN_DBD = 0.0
LORA_FEED_LOSS_DB = 0.0
MAX_MESSAGE = 120
BATTERY_DIVIDER = 4.9 * 1.045  # nominal calibration; verify with meter.
BATTERY_EMPTY = 3.3
BATTERY_FULL = 4.2
MAX_CLIENTS = 8
HISTORY = 12
# RAM GPS track, one averaged point/minute. Capacity reduced if RAM is low.
# Explicit SAVE TRACKING or POWER OFF/YES appends CSV and clears saved RAM records.
TRACK_ARCHIVE = "/track.csv"
TRACK_MAX_RECORDS = 16384  # 256 KiB; limited to 1/4 of free heap after 64 KiB reserve
POSITION_BEACON_INTERVAL = 0
POSITION_BEACON_PSK = ""
WEB_CONFIG_ENABLED = True
FIRST_SENTENCE = "GNGGA"
IGNORE_DATE = 0  # required: GPS is the only calendar source
PPS_ENABLED = True  # soft GPIO IRQ only; False selects NMEA timing
PPS_SECOND_SHIFT = 0  # whole-second PPS/GGA alignment correction
# Fixed home coordinates are recommended. None learns the first fresh fix
# while connected as STA, for this boot only. No fix => no automatic Wi-Fi off.
HOME_POSITION = None  # (latitude, longitude), decimal degrees
HOME_RADIUS_M = 100
WIFI_AP_CHANNEL = 6
# STA 160 MHz at >=4.1 V; otherwise 80 MHz. AP/OFF always 80 MHz.
# Auto departure OFF resumes STA on a fresh fix within HOME_RADIUS_M.
# Manual OFF/AP stays selected until explicitly changed.
# AP is manual only; configured SSID/PSK and static IP are reused.

# Experimental independent NTP and GNSS workers. False = cooperative baseline.
THREADED_IO = True
