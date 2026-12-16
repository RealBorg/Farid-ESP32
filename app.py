"""FRD Heltec V3 / V4.3 console v0.31.0."""
from machine import Pin, I2C, UART, ADC
import time
import sys
from time import ticks_ms, ticks_us, ticks_diff, sleep_ms
import network
import select
import config as C
from gnss import GNSS, checksum_ok, command, hemisphere
from gnss_uart import negotiate as negotiate_gnss_uart, valid_nmea
from radio import Radio
from rfparams import settings as rf_settings, BW_HZ
from hardware import Board
from net import Services, Readiness
from power import settings as power_settings, bounds as power_bounds
import loraframe
from webconfig import load as load_web_config
from timebase import iso_ns
from clock_precision import benchmark as benchmark_clock_precision
from ramlog import Log
from sysstat import VERSION, uptime_text
from pages import TITLES, PAGE_ORDER
from webui import WebUI
from position import Position
import statusapi
from scheduler import unix_seconds, valid, stamp
from store import Store, DEFAULT_TRACK_RECORDS
from acquisition import Acquisition
from beacon import Beacon
from button import Button
from ui import UI
from mobile import Departure
from scheduler import OFFSET
from timebase import NS
from clocksvc import ntp_quality
import machine
import _thread
from workers import Worker, Mailbox, gnss_loop, ntp_loop, ntp_socket
import binascii
from typography import init_fonts, tiny_text, seven_segment, nav_text as big_nav_text


def record_performance(row, start):
    elapsed = ticks_diff(ticks_us(), start)
    row['count'] += 1
    row['time'] += elapsed
    if elapsed > row['max']:
        row['max'] = elapsed


def age_text(ms):
    s = max(0, ms // 1000)
    if s < 60: return "%ds" % s
    if s < 3600: return "%dm" % (s//60)
    if s < 86400: return "%dh" % (s//3600)
    return "%dd" % (s//86400)


def visible(data):
    return ''.join(chr(b) if 32 <= b < 127 else '.' for b in data)


def wrap(lines, width=16):
    result = []
    for line in lines:
        if not line:
            result.append('')
        else:
            result.extend(line[i:i+width] for i in range(0,len(line),width))
    return result


def sky_fields(row):
    system, prn, elev, az, snr = row
    ident = '%s%02d' % ('U' if system == 'G' else system, prn)
    return (ident + ' A' + ('---' if az is None else '%03d' % az),
            'E' + ('---' if elev is None else '%03d' % elev) +
            ' S' + ('--' if snr is None else '%02d' % snr))



class App:
    def __init__(self):
        self.log = Log()
        # The RTC must never carry a stale date across a warm reset. UTC is
        # supplied exclusively by the virtual GNSS clock, not the RTC.
        machine.RTC().datetime((2000,1,1,5,0,0,0,0))
        for target, alias, default in (('WIFI_SSID','WLAN_SSID',''),('WIFI_PASSWORD','WLAN_PSK',''),('IP','IPADDR',''),('GPS_BAUD','GPS_BPS',9600)):
            if hasattr(C,alias): setattr(C,target,getattr(C,alias))
            elif not hasattr(C,target): setattr(C,target,default)
        if not hasattr(C,'DNS'): C.DNS=C.GATEWAY
        try: load_web_config(C)
        except (ValueError,OSError,TypeError,KeyError) as e: self.log_event('Ignoring invalid web configuration')
        if getattr(C,'IGNORE_DATE',0): raise ValueError('GPS-only clock requires IGNORE_DATE=0')
        self.board = Board(C)
        # Release pad holds left by a previous deep-sleep shutdown.
        try:
            import esp32
            esp32.gpio_deep_sleep_hold(False)
            pads = [(36,1), (37,1-self.board.adc_active), (8,1), (12,1)]
            if self.board.fem:
                pads.extend(((34,1), (2,0), (5,0), (7,0)))
            for gpio, level in pads:
                Pin(gpio, Pin.OUT, value=level, hold=False)
        except (AttributeError, TypeError, ValueError, OSError):
            pass
        try: machine.freq(80000000)
        except (AttributeError,ValueError,OSError) as e: self.log_event('CPU frequency:',e)
        self.clock_precision = benchmark_clock_precision(machine, time)
        self.log_event('Clock precision:', self.clock_precision['ntp_precision'])
        if self.clock_precision.get('restore_error'):
            self.log_event('Clock precision restore:', self.clock_precision['restore_error'])
        self.log_event('Board:', self.board.name)
        calibration = int(round(C.CALIBRATION*1000)) if hasattr(C,'CALIBRATION') else getattr(C,'GPS_TIME_CALIBRATION_MS',0)
        self.gps = GNSS(pps_shift=getattr(C,'PPS_SECOND_SHIFT',0),
                        gps_baud=C.GPS_BAUD, calibration_ms=calibration,
                        first=getattr(C,'FIRST_SENTENCE','GNGGA'),
                        precision=self.clock_precision['ntp_precision'])
        self.log.clock = self.epoch
        self.log_event('Waiting for GNSS UTC; reset cause:',machine.reset_cause())
        self.position = Position(lambda: self.epoch(), lambda: self.live_position())
        # Fixed-size, boot-lifetime profiling counters; all durations in us.
        self.performance = {name: {'count': 0, 'time': 0, 'max': 0}
                            for name in ('loop', 'pps', 'gps', 'ntp', 'udp',
                                         'radio', 'wifi', 'tcp', 'beacon', 'battery',
                                         'display', 'wait', 'gps_dispatch')}
        self.critical_tick=None
        self.critical_max_us=0
        self.critical_over_5ms=0
        self.critical_count=0
        self.store = None
        self.acq = None
        self.beacon = Beacon(getattr(C, "POSITION_BEACON_INTERVAL", 0),
                             getattr(C, "POSITION_BEACON_PSK", ""),
                             binascii.hexlify(machine.unique_id()).decode())
        self.log_event(self.beacon.info())
        self.gps_buf = b''
        self.last_nmea = None
        self.gps_config_sent = False
        self.gps_uart_status = None
        self.messages = []
        self.radio = self.oled = self.uart = self.adc = self.services = None
        self.idle_poll = Readiness()
        self.threaded_io = getattr(C, 'THREADED_IO', True)
        if self.threaded_io and getattr(sys.implementation, '_thread', 'GIL') == 'unsafe':
            self.threaded_io = False
            self.log_event('Unsafe no-GIL build: cooperative IO selected')
        self.gps_worker = self.ntp_worker = self.ntp_sock = None
        self.gps_totals = {}
        self.gnss_enabled = self.board.gps_enabled
        self.gnss_standby = False
        self.ntp_previous = None
        self.ntp_totals = {}
        self.ntp_last_error = None
        self.uart_lock = _thread.allocate_lock()
        self.gps_fixes = Mailbox(64)
        self.gps_forward = Mailbox(128)
        self.gps_logs = Mailbox(16)
        self.nmea_forward_enabled = False
        self.forward_drops_seen = 0
        self.last_queued_fix = None
        self.radio_status = 'init'
        self.tx_power = None
        self.tx_power_error = None
        self.battery = None
        self.temperature = None
        self.wifi_pm = None
        self.voltage_profile = 'UNKNOWN'
        self.screen_timeout = 60
        self.screen_off = False
        self.screen_activity = ticks_ms()
        self.page = 1
        self.last_draw = None
        self.last_render = None
        self.last_bat = None
        self.adc_started = None
        self.last_wifi = None
        self.wifi_status = 'init'
        self.ui = UI()
        self.button = Button(Pin(0, Pin.IN, Pin.PULL_UP))
        self.log_event('USER button: SOFT, both edges')
        self.manual_result = None
        self.manual_pending = False
        self.manual_text = ''
        self.power_off_requested = False
        # OLED and radio share board power dependencies; leave Vext enabled.
        self.vext = Pin(36, Pin.OUT, value=0)
        self.init_oled()
        self.init_gps()
        self.gnss_enabled = self.uart is not None
        self.init_battery()
        self.init_radio()
        self.wlan = network.WLAN(network.STA_IF)
        self.wlan.active(False)
        self.ap = network.WLAN(network.AP_IF)
        self.ap.active(False)
        self.wifi_mode = 'OFF'
        self.stationary = None
        self.cpu_target = None
        self.auto_wifi_off = False
        self.sta_connected = False
        self.departure = Departure(getattr(C,'HOME_POSITION',None), getattr(C,'HOME_RADIUS_M',100))
        self.set_wifi('STA' if C.WIFI_SSID else 'OFF')
        self.battery_sample(ticks_ms())
        self.store = Store(max(0,int(getattr(C,'TRACK_MAX_RECORDS',DEFAULT_TRACK_RECORDS))),
                           archive=getattr(C,'TRACK_ARCHIVE','/track.csv'))
        if self.store.archive_error: self.log_event('Track archive:',self.store.archive_error)
        self.acq = Acquisition(self.store)
        self.position.track = self.acq
        self.draw(force=True)

    def log_event(self, *parts):
        print(*parts)
        log = getattr(self, 'log', None)
        if log is not None:
            log.add(*parts)

    def init_oled(self):
        try:
            from ssd1306 import SSD1306_I2C
            self.oled_reset = Pin(21, Pin.OUT, value=0)
            sleep_ms(100)
            self.oled_reset.value(1)
            sleep_ms(50)
            self.i2c = I2C(0, sda=Pin(17), scl=Pin(18), freq=400000)
            self.log_event('I2C:', [hex(a) for a in self.i2c.scan()])
            self.oled = SSD1306_I2C(128,64,self.i2c,addr=0x3c)
            init_fonts()
            self.log_event('OLED ready')
        except Exception as e:
            self.log_event('OLED init failed:', e)

    def init_gps(self, resume=False):
        if not self.board.gps_enabled:
            self.log_event('GNSS disabled (optional external receiver on V3)')
            return
        try:
            if not resume:
                self.gps_config_sent = False
            if self.board.fem and not resume:
                self.gps_reset = Pin(42, Pin.OUT, value=0)
                self.gps_wake = Pin(40, Pin.OUT, value=1)
                self.gps_power = Pin(34, Pin.OUT, value=0)
                sleep_ms(150)
                self.gps_reset.value(1)
            previous_baud = self.gps.gps_baud
            self.uart = UART(1, baudrate=previous_baud, bits=8, parity=None, stop=1,
                             rx=Pin(self.board.gps_rx), tx=Pin(self.board.gps_tx),
                             rxbuf=4096, timeout=0, timeout_char=0)
            # On standby resume the receiver must be awake before probing.
            # No GNSS worker or cooperative UART polling is active yet.
            if resume and self.board.fem:
                self.gps_wake.value(1)
            if getattr(C,'GPS_AUTO_BAUD',self.board.fem):
                def set_baud(rate):
                    self.uart.init(baudrate=rate, bits=8, parity=None, stop=1,
                                   rx=Pin(self.board.gps_rx), tx=Pin(self.board.gps_tx),
                                   rxbuf=4096, timeout=0, timeout_char=0)
                self.gps_uart_status = negotiate_gnss_uart(
                    self.uart, set_baud, C.GPS_BAUD, time, previous=previous_baud)
                self.gps.set_baud(self.gps_uart_status['baud'],
                                  invalidate=self.gps_uart_status['change_attempted'])
                if self.gps_uart_status['change_attempted']:
                    self.gps_config_sent = False
                self.log_event('GNSS UART baud:', self.gps_uart_status)
            else:
                self.gps_uart_status = {'target_baud':C.GPS_BAUD,'baud':previous_baud,
                                        'verified':False,'state':'manual'}
            self.gps_buf = b''
            if not self.threaded_io:
                self.idle_poll.register(self.uart, select.POLLIN)
            self.log_event('GNSS UART ready')
            try:
                if getattr(C, 'PPS_ENABLED', True) and self.board.pps_pin is not None:
                    self.gps.pps.attach(Pin(self.board.pps_pin, Pin.IN))
                    self.log_event('PPS GPIO%d:' % self.board.pps_pin, self.gps.pps.capture)
                else:
                    self.log_event('PPS disabled or no PPS pin; NMEA timing')
            except Exception as e:
                self.log_event('PPS init failed; NMEA timing:', e)
        except Exception as e:
            # Never start a reader using a possibly mismatched baud after
            # an exception during UART initialization or negotiation.
            uart = self.uart
            self.uart = None
            if uart is not None:
                if not self.threaded_io:
                    try: self.idle_poll.unregister(uart)
                    except (KeyError, OSError, ValueError): pass
                try: uart.deinit()
                except OSError: pass
            self.gps_uart_status = {'target_baud':C.GPS_BAUD, 'baud':None,
                                    'verified':False, 'state':'error', 'error':str(e)}
            self.log_event('GNSS init failed:', e)

    def init_battery(self):
        try:
            self.adc_enable = Pin(37, Pin.OUT, value=1-self.board.adc_active)
            self.adc = ADC(Pin(1), atten=ADC.ATTN_2_5DB)
        except Exception as e:
            self.log_event('ADC init failed:', e)

    def init_radio(self):
        self.rf = None
        try:
            self.rf = rf_settings(C)
            tx, rx, sf, bw, cr = self.rf
            try:
                self.tx_power = power_settings(C, getattr(self,'board',None))
            except (ValueError, TypeError, OverflowError) as e:
                self.tx_power_error = str(e)
                self.log_event('LoRa TX disabled:', e)
            # Invalid power settings must not prevent reception.
            self.radio = Radio(tx, self.tx_power[0] if self.tx_power else -9, fem=self.board.fem, rx_frequency=rx, sf=sf, bw=bw, cr=cr)
            if self.tx_power:
                self.log_event('LoRa power: drive %d dBm, connector ~%d dBm, ERP ~%.1f mW' % self.tx_power)
            self.radio_status = 'RX'
            self.log_event('LoRa RX ready:', rx)
        except Exception as e:
            self.radio_fault(e)

    def radio_fault(self, e):
        self.log_event('LoRa fault:', e)
        self.radio_status = 'ERROR'
        if self.manual_pending:
            self.finish_manual_beacon('radio fault')
        if self.radio:
            try:
                self.radio.close()
            except Exception:
                pass
        self.radio = None
        self.board.disable_fem(Pin)

    def read_gps(self):
        if not self.uart:
            return
        with self.uart_lock:
            data = self.uart.read(512)
            received_us = ticks_us()
        if not data:
            return
        self.gps_buf += data
        while True:
            end = self.gps_buf.find(b'\n')
            if end < 0:
                break
            raw = self.gps_buf[:end]
            self.gps_buf = self.gps_buf[end+1:]
            wire_bytes = len(raw)+1  # include the actual CR/LF terminator
            # Estimate earlier completion from bytes following this newline.
            # Does not correct unknown UART buffering/scheduling delay.
            line_tick = time.ticks_add(received_us, -(len(self.gps_buf)*10000000//self.gps.gps_baud))
            raw = raw.rstrip(b'\r')
            if not raw.startswith(b'$') or len(raw)>250:
                continue
            try:
                line = raw.decode('ascii')
            except (UnicodeError, ValueError):
                continue
            self.last_nmea = ticks_ms()
            self.gps.sentence(line, line_tick, wire_bytes)
            if self.threaded_io:
                fix = self.gps.fix_observation
                if fix is not None and fix is not self.last_queued_fix:
                    if self.gps_fixes.put(fix): self.last_queued_fix = fix
            elif self.gps.fix_observation is not self.position.record:
                self.position.update(self.gps.fix_observation)
            if valid_nmea(raw):
                status = self.gps_uart_status
                if status is not None and not status.get('verified'):
                    # Late output at the selected baud can validate the UART.
                    # Never silently mark a failed speed transition successful.
                    self.gps_uart_status = dict(status, verified=True,
                        state='late_nmea' if status['state'] != 'manual' else 'manual')
            if not self.gps_config_sent and checksum_ok(line):
                # Wait until the receiver is actually sending valid NMEA.
                self.gps_config_sent = True
                mode = (getattr(self,'board',None) or Board(C)).gps_constellations
                if mode is not None:
                    if 1 <= mode <= 7:
                        msg = command('PCAS04,%d' % mode).rstrip(b'\r\n')
                        self.gps_log('GNSS constellation command:', msg, self.send_gps(msg))
                    else:
                        self.gps_log('Invalid GPS_CONSTELLATIONS:', mode)
        if len(self.gps_buf)>512:
            self.gps_buf = b''
        # Forward the original bytes only after dispatching complete sentences.
        if self.threaded_io:
            if self.nmea_forward_enabled: self.gps_forward.put(data)
        elif self.services:
            self.services.broadcast('nmea', data)

    def gps_log(self, *parts):
        if self.threaded_io: self.gps_logs.put(parts)
        else: self.log_event(*parts)

    def drain_gps(self):
        # Only the main thread touches position caches, track, logs and clients.
        if not self.threaded_io: return
        self.nmea_forward_enabled = bool(self.services and
            any(c.kind == 'nmea' for c in self.services.clients))
        for row in self.gps_fixes.take(): self.position.update(row)
        for parts in self.gps_logs.take(): self.log_event(*parts)
        chunks = self.gps_forward.take()
        drops = self.gps_forward.dropped
        if drops != self.forward_drops_seen:
            self.forward_drops_seen = drops
            self.log_event('NMEA bridge overflow; dropped chunks:', drops)
            if self.services:
                for client in self.services.clients[:]:
                    if client.kind == 'nmea': self.services.drop(client)
            self.nmea_forward_enabled = False
            return
        if chunks and self.nmea_forward_enabled:
            self.services.broadcast('nmea', b''.join(chunks))

    def start_worker(self, name, job, stats=None):
        worker = Worker(name, job, stats)
        worker.start()
        return worker

    def ensure_ntp(self):
        if not self.threaded_io: return
        if self.ntp_worker and self.ntp_worker.running: return
        self.stop_ntp()
        try:
            sock = ntp_socket()
            self.ntp_sock = sock
            self.ntp_worker = self.start_worker('ntp', lambda w: ntp_loop(w,sock,self.gps), self.ntp_totals)
            self.log_event('NTP worker ready')
        except (OSError, RuntimeError, MemoryError) as e:
            self.stop_ntp()
            self.ntp_last_error = str(e)
            self.log_event('NTP worker start:', e)

    def stop_ntp(self):
        if self.ntp_worker:
            self.ntp_worker.stop()
            if self.ntp_worker.error:
                self.ntp_last_error = self.ntp_worker.error
                self.log_event('NTP worker:', self.ntp_worker.error)
            self.ntp_previous = self.ntp_worker.snapshot()
            self.ntp_worker = None
        if self.ntp_sock:
            self.ntp_sock.close()
            self.ntp_sock = None

    def thread_status(self):
        return {'enabled':self.threaded_io,
                'gnss':bool(self.gps_worker and self.gps_worker.running),
                'ntp':bool(self.ntp_worker and self.ntp_worker.running),
                'gnss_error':self.gps_worker.error if self.gps_worker else None,
                'ntp_error':self.ntp_worker.error if self.ntp_worker else None,
                'ntp_last_error':self.ntp_last_error,
                'fix_drops':self.gps_fixes.dropped,'nmea_drops':self.gps_forward.dropped,
                'log_drops':self.gps_logs.dropped}

    def send_gps(self, message):
        # ASCII command lines only. TCP framing is normalized to CRLF.
        if not self.uart or not message or len(message) > 250 or any(b < 32 or b > 126 for b in message):
            return False
        data = message + b'\r\n'
        try:
            with self.uart_lock:
                return bool(self.uart and self.uart.write(data) == len(data))
        except OSError as e:
            self.gps_log('GNSS UART write:', e)
            return False

    def read_radio(self):
        if not self.radio:
            return
        try:
            result = self.radio.poll()
        except Exception as e:
            self.radio_fault(e)
            return
        if not result:
            return
        if result[0]=='tx':
            self.radio_status = 'RX'
            status = 'TX '+result[1]
            if self.manual_pending:
                self.finish_manual_beacon(None if result[1]=='ok' else result[1])
            self.log_event(status)
            if self.services:
                self.services.broadcast('lora', ('['+status+']\r\n').encode())
            return
        _, raw, rssi, snr = result
        kind = 'unframed'
        framed = loraframe.parse(raw)
        netid = addr = None
        if framed is not None:
            netid, addr, payload = framed
            payload = payload.rstrip(b'\r\n')
            beacon = getattr(self,'beacon',None)
            kind = 'plain'
            if beacon:
                payload, kind = beacon.receive(payload)
            text = visible(payload)
            raw_text = text
            if kind == 'authenticated':
                text = '[PSK] '+text
            elif text.startswith(('[PSK]', '[ENC ')):
                text = '[PLAIN] '+text
        else:
            text = 'HEX '+''.join('%02X' % b for b in raw)
            raw_text = text
        text = loraframe.display(text, netid, addr, C.LORA_NETID, C.LORA_ADDR)
        # Short on-screen history, full content on TCP and HTTP.
        self.messages.append((self.gps.now(), text, rssi, snr, self.gps.clock_status(), self.gps.uptime(), (self.epoch() or None), kind == 'authenticated', raw_text, netid, addr, raw))
        if len(self.messages)>C.HISTORY:
            self.messages.pop(0)
        self.log_event('LoRa RX', rssi, snr)  # message content remains in LoRa history
        if self.services:
            self.services.broadcast('lora', text.encode()+b'\r\n')

    def send_packet(self, message, netid=None, addr=None, pwr=None):
        # Shared TX path: no duty-cycle lockout; radio busy protection remains.
        if not C.LORA_TX_ENABLED:
            return 'TX disabled'
        if getattr(self,'tx_power_error',None):
            return 'invalid TX power configuration'
        if not self.radio:
            return 'radio unavailable'
        if not message or 4+len(message)+2>255 or any(b<32 or b>126 for b in message):
            return 'invalid packet length or content'
        try:
            header = loraframe.header(C.LORA_NETID if netid is None else netid, C.LORA_ADDR if addr is None else addr)
            drive, _, _ = power_settings(C, self.board, pwr)
        except (ValueError, TypeError, OverflowError) as e:
            return str(e)
        try:
            packet=header+message+b'\r\n'
            error = self.radio.send(packet, drive)
        except Exception as e:
            self.radio_fault(e)
            return 'radio fault'
        if error:
            return error
        self.radio_status = 'TX'
        return None

    def send(self, message):
        if not message or len(message)>C.MAX_MESSAGE or any(b<32 or b>126 for b in message):
            return 'ERR: printable ASCII only'
        error = self.send_packet(message)
        return 'ERR: '+error if error else 'OK: TX started'

    def web_power_bounds(self):
        return power_bounds(self.board.fem)

    def web_send(self,message,encrypt=False,netid=None,addr=None,pwr=None):
        if not message or len(message)>C.MAX_MESSAGE or any(b<32 or b>126 for b in message): return 'ERR: printable ASCII only; message too long or empty'
        if encrypt:
            if not self.beacon.envelope: return 'ERR: encryption unavailable'
            try: message=self.beacon.envelope.seal(message)
            except Exception: return 'ERR: encryption failed'
        error=self.send_packet(message,netid,addr,pwr)
        return 'ERR: '+error if error else 'OK: TX started'

    def beacon_poll(self):
        # No archival or reference-position transmissions. A fresh complete fix
        # must have been accepted by acquisition. SIV requires no runtime RNG.
        if not self.beacon.interval or self.beacon.error:
            return
        uptime = self.gps.uptime()
        if uptime < self.beacon.next_attempt:
            return
        with self.gps.lock:
            row = self.acq.current
            live = self.live_position() and row == self.gps.fix_observation
            raw = self.gps.now_ns()
        if raw is None: return
        ns = raw+OFFSET*NS
        self.beacon.poll(uptime,ns//NS,row,live,self.send_packet,ns)

    def manual_beacon(self):
        with self.gps.lock:
            raw = self.gps.now_ns()
            uptime, row, live = self.gps.uptime(), self.gps.fix_observation, self.live_position()
        self.manual_text = ''
        if raw is None:
            self.manual_result = 'WAIT FIX'
        else:
            ns = raw+OFFSET*NS
            self.manual_result = self.beacon.transmit(uptime,ns//NS,row,live,self.send_packet,ns)
            if self.beacon.attempt_text is not None:
                self.manual_text = self.beacon.attempt_text.decode('ascii')
        if self.manual_result == 'TX STARTED':
            self.manual_pending = True
            self.ui.notify('SENDING BEACON', self.manual_text, pending=True)
        else:
            self.finish_manual_beacon(self.manual_result)
        return self.manual_result

    def finish_manual_beacon(self, error):
        self.manual_pending = False
        self.manual_result = 'TX OK' if error is None else error
        if error is None:
            self.ui.notify('BEACON SENT', self.manual_text)
        else:
            self.ui.notify('BEACON FAILED', str(error))
        self.screen_activity = ticks_ms()
        self.last_render = None

    def close_network(self):
        self.stop_ntp()
        if self.services:
            self.services.close()
            self.services = None

    def set_wifi(self, mode):
        if mode not in ('STA','AP','OFF'):
            raise ValueError('WiFi mode')
        # Never run both interfaces or DHCP servers on the same address.
        self.close_network()
        self.wlan.active(False)
        self.ap.active(False)
        self.wifi_mode = 'OFF'
        self.wifi_status = 'off'
        self.wifi_pm = None
        self.last_wifi = None
        self.sta_connected = False
        self.departure.reset()
        self.auto_wifi_off = False  # explicit mode selection cancels auto-return
        try:
            if mode != 'OFF' and not C.WIFI_SSID:
                raise ValueError('WiFi SSID missing')
            if mode == 'STA':
                self.wlan.active(True)
                try:
                    self.wlan.config(pm=network.WLAN.PM_NONE)
                    self.wifi_pm = 'NONE'
                except (AttributeError,ValueError,OSError) as e: self.log_event('WiFi PM:',e)
                self.wifi_status = 'connecting'
            elif mode == 'AP':
                # Refuse to broadcast an open copy of a configured network.
                if not C.WIFI_PASSWORD or not 8<=len(C.WIFI_PASSWORD.encode())<=63:
                    raise ValueError('AP requires WPA2 PSK (8..63 bytes)')
                self.ap.active(True)
                ip, mask = (C.IP,C.NETMASK) if C.IP else ('192.168.4.1','255.255.255.0')
                self.ap.ifconfig((ip,mask,ip,ip))
                self.ap.config(ssid=C.WIFI_SSID, key=C.WIFI_PASSWORD,
                               security=network.WLAN.SEC_WPA2,
                               channel=getattr(C,'WIFI_AP_CHANNEL',6), max_clients=2)
                self.wifi_status = ip
            self.wifi_mode = mode
        except (OSError,ValueError,TypeError,AttributeError) as e:
            self.wlan.active(False)
            self.ap.active(False)
            self.log_event('WiFi mode failed:', e)
        self.power_policy(force=True)
        self.log_event('WiFi mode:',self.wifi_mode)
        return self.wifi_mode == mode

    def wifi(self, now):
        if self.wifi_mode == 'OFF':
            if self.auto_wifi_off:
                with self.gps.lock:
                    row = self.gps.fix_observation if self.live_position() else None
                if self.departure.returned(row):
                    self.log_event('Home: %.0f m; enabling WiFi STA' % self.departure.distance)
                    if not self.set_wifi('STA'):
                        self.auto_wifi_off = True
            return
        if not C.WIFI_SSID:
            self.wifi_status='no SSID'
            return
        ap_mode = self.wifi_mode == 'AP'
        connected = not ap_mode and self.wlan.isconnected()
        if not ap_mode:
            with self.gps.lock:
                row = self.gps.fix_observation if self.live_position() else None
            old_home = self.departure.home
            departed = self.departure.observe(connected,row)
            if old_home is None and self.departure.home is not None:
                self.log_event('Home position learned (RAM)')
            if connected != self.sta_connected:
                self.log_event('WiFi connected' if connected else 'WiFi disconnected')
                self.sta_connected = connected
            if departed:
                self.log_event('Mobile: %.0f m from home' % self.departure.distance)
                self.set_wifi('OFF')
                self.auto_wifi_off = True
                return
        if ap_mode or connected:
            self.wifi_status = (self.ap if ap_mode else self.wlan).ifconfig()[0]
            self.ensure_ntp()
            if not self.services and (self.last_wifi is None or ticks_diff(now,self.last_wifi)>=1000):
                self.last_wifi = now
                try:
                    day = getattr(C, 'DAYTIME_PORT', 13)
                    tp = getattr(C, 'TIME_PORT', 37)
                    tcp = [('lora', C.LORA_PORT), ('http', 80)]
                    if self.uart:
                        tcp.insert(0, ('nmea', 2947))
                    udp = []
                    for kind, port in (('daytime', day), ('time', tp), ('ntp', 123)):
                        if port is not None and not (kind == 'ntp' and self.threaded_io):
                            udp.append((kind, port))
                            if kind != 'ntp': tcp.append((kind, port))
                    self.services = Services(tcp, C.MAX_CLIENTS, C.MAX_MESSAGE, self.send,
                                             self.page_text, self.send_gps, self.gps, udp,
                                             self.store, WebUI(self,C), self.json_status, self.idle_poll)
                    self.log_event('TCP services ready:', self.wifi_status)
                except OSError as e:
                    self.log_event('TCP bind failed:', e)
            return
        if self.services:
            self.services.close()
            self.services = None
        self.stop_ntp()
        self.wifi_status = 'connecting'
        if self.last_wifi is None or ticks_diff(now,self.last_wifi)>=15000:
            self.last_wifi = now
            try:
                self.wlan.disconnect()
                if C.IP: self.wlan.ifconfig((C.IP,C.NETMASK,C.GATEWAY,C.DNS or C.GATEWAY))
                try: self.wlan.config(pm=network.WLAN.PM_NONE)
                except (AttributeError,ValueError,OSError) as e: self.log_event('WiFi PM:',e)
                if not C.WIFI_PASSWORD:
                    self.wlan.connect(C.WIFI_SSID)
                else:
                    self.wlan.connect(C.WIFI_SSID,C.WIFI_PASSWORD)
                self.log_event('WiFi connecting')
            except OSError as e:
                self.wifi_status = 'error'
                self.log_event('WiFi:', e)

    def json_status(self,path):
        if path == '/sys_perf.json':
            # Copy completed calls; the HTTP request itself is still in progress.
            out = {name: dict(row, avg=(row['time']/row['count'] if row['count'] else 0))
                   for name, row in self.performance.items()}
            if self.gps_worker: out.update(self.gps_worker.snapshot())
            elif self.gps_totals: out.update({k:dict(v,avg=v['time']/v['count'] if v['count'] else 0) for k,v in self.gps_totals.items()})
            if self.ntp_worker: out.update(self.ntp_worker.snapshot())
            elif self.ntp_previous: out.update(self.ntp_previous)
            return out
        if path in ('/time.json','/time_stat.json','/gnss.json','/nav.json','/nav_stat.json','/nav_sky.json'):
            with self.gps.lock:
                return statusapi.snapshot(self,C,path)
        return statusapi.snapshot(self,C,path)

    def power_policy(self,force=False):
        # Wi-Fi role sets display timeout, measured voltage caps CPU frequency.
        stationary = self.wifi_mode == 'STA'
        self.voltage_profile = ('UNKNOWN' if self.battery is None else
                                'HIGH' if self.battery >= 4.1 else 'LOW')
        target = 160000000 if stationary and self.voltage_profile == 'HIGH' else 80000000
        if stationary != self.stationary or force:
            self.stationary = stationary
            self.screen_timeout = 300 if stationary else 60
        if target == getattr(self,'cpu_target',None) and not force: return
        try:
            machine.freq(target)
            self.cpu_target = target
            self.log_event('Power profile:', 'STA' if stationary else 'MOBILE', target//1000000, 'MHz')
        except (ValueError,OSError) as e: self.log_event('CPU frequency:',e)

    def menu_actions(self):
        items = ['SEND BEACON']
        if self.wifi_mode != 'AP': items.append('ENABLE WIFI AP')
        if self.wifi_mode != 'STA': items.append('ENABLE WIFI STA')
        if self.wifi_mode != 'OFF' or getattr(self,'auto_wifi_off',False): items.append('DISABLE WIFI')
        if self.board.fem and self.board.gps_enabled:
            items.append('GNSS STANDBY' if self.gnss_enabled else 'GNSS RESUME')
        return tuple(items+['SAVE TRACKING','POWER OFF','BACK'])

    def set_gnss(self, enabled):
        # Only V4.3 has the L76K WAKEUP control in this firmware.
        if not self.board.fem or not self.board.gps_enabled:
            return False
        if enabled and self.uart: return True
        if not enabled and getattr(self,'gnss_standby',False): return True
        if not enabled and not hasattr(self,'gps_wake'): return False
        if not enabled:
            if self.gps_worker:
                self.gps_worker.stop()
                self.gps_worker = None
            self.drain_gps()
            self.nmea_forward_enabled = False
            self.gps.pps.close()
            if self.uart:
                if not self.threaded_io: self.idle_poll.unregister(self.uart)
                with self.uart_lock:
                    self.uart.deinit()
                    self.uart = None
            self.gps_wake.value(0)  # standby: supply stays on, no reset
            self.gnss_standby = True
            self.gnss_enabled = False
            self.last_nmea = None
            self.gps_buf = b''
            # Keep the module configuration: standby does not reset it.
            self.last_queued_fix = None
            # Retain the virtual UTC mapping and frequency history. Invalidate
            # old parser state and immediately disqualify the NTP reference.
            with self.gps.lock:
                g = self.gps
                g.last_fix_ms = g.motion_ms = g.last_gsa_ms = None
                g.fix_observation = g.last_rmc_epoch = None
                g._gga_time = g._dated_time = None
                g.gga_second = g.gga_fix_second = g.rmc_second = None
                g.cartesian_fix = g.cartesian_ms = None
                g.last_clock_sample = None
                g.gsa.clear(); g.gsv.clear(); g._gsv_pending.clear()
                g.quality = 0
                g.synced = g.coarse = False
                st = g.clock.state
                if st[0] is not None:
                    g.clock.state = st[:4]+('HOLDOVER',)+st[5:]
            self.close_network()
            self.last_wifi = None
            self.log_event('GNSS standby')
            return True
        resume = getattr(self,'gnss_standby',False)
        self.init_gps(resume=resume)
        self.gnss_enabled = self.uart is not None
        if self.gnss_enabled and resume:
            self.gnss_standby = False
            self.log_event('GNSS resumed')
        if self.gnss_enabled and self.threaded_io:
            self.gps_worker = self.start_worker('gnss', lambda w: gnss_loop(w,self), self.gps_totals)
        if self.gnss_enabled:
            # Recreate listeners to restore NMEA bridge if AP/STA started while off.
            self.close_network()
            self.last_wifi = None
        return self.gnss_enabled

    def battery_sample(self, now):
        if self.adc_started is None:
            if self.last_bat is not None and ticks_diff(now,self.last_bat)<10000: return
            if self.adc is not None:
                self.adc_enable.value(self.board.adc_active)
                self.adc_started=now
                return
        elif ticks_diff(now,self.adc_started)<5: return
        self.last_bat=now; self.adc_started=None; self.battery=None
        if self.adc is not None:
            try:
                v=sum(self.adc.read_uv() for _ in range(8))/8e6*self.board.adc_divider
                self.battery=v if 2.5<=v<=4.5 else None
            except Exception as e: self.log_event('Battery ADC:',e)
            finally: self.adc_enable.value(1-self.board.adc_active)
        self.temperature=None
        try:
            import esp32
            t=esp32.mcu_temperature()
            if -40<=t<=125: self.temperature=t
        except (ImportError,AttributeError,OSError,ValueError,TypeError): pass
        self.power_policy()

    def system2_lines(self):
        info=statusapi.system_static(self,C)
        return ['HW: '+info['hardware'], 'CPU: '+info['cpu'],
                'OS: '+info['os'], 'SW: '+info['software'],
                'SSID: '+info['ssid']]

    def system1_lines(self):
        info=statusapi.system(self,C)
        mem=info['memory']; total=mem['available']
        pct='--' if not total else '%d%%'%(100*mem['used']//total)
        freq=info['frequency']; temp=info['temperature']
        return ['BAT: '+self.battery_status(),
                'UP: '+uptime_text(self.gps.uptime()),
                'CPU: '+('--' if freq is None else '%dMHz'%freq),
                'IP: '+(info['net']['ip'] or '--'),
                'MCU TEMP: '+('--' if temp is None else '%.1fC'%temp),
                'MEM: '+pct]

    def battery_text(self):
        if self.battery is None:
            return 'Bat: --'
        pct = min(100,max(0,round(100*(self.battery-C.BATTERY_EMPTY)/(C.BATTERY_FULL-C.BATTERY_EMPTY))))
        return 'Bat:%d%% %.2fV' % (pct,self.battery)

    def button_dispatch(self):
        event = self.button.poll()
        if event is None:
            return
        self.screen_activity = ticks_ms()
        if self.screen_off:
            self.last_render = None
            return
        if self.ui.mode == 'screen': self.ui.actions = self.menu_actions()
        action = self.ui.gesture(event)
        if action == 'next':
            self.page = PAGE_ORDER[(PAGE_ORDER.index(self.page)+1)%len(PAGE_ORDER)]
        elif action == 'SEND BEACON':
            self.manual_beacon()
        elif action in ('ENABLE WIFI AP','ENABLE WIFI STA','DISABLE WIFI'):
            mode = {'ENABLE WIFI AP':'AP','ENABLE WIFI STA':'STA','DISABLE WIFI':'OFF'}[action]
            ok = self.set_wifi(mode)
            self.ui.notify('WIFI', self.wifi_status if ok else 'Mode failed')
        elif action in ('GNSS RESUME','GNSS STANDBY'):
            try:
                ok = self.set_gnss(action == 'GNSS RESUME')
            except Exception as e:
                self.log_event('GNSS mode failed:',e)
                ok = False
            self.ui.notify('GNSS', ('Resuming' if self.gnss_enabled else 'Standby') if ok else 'Failed')
        elif action == 'SAVE TRACKING':
            self.save_tracking()
        elif action == 'POWER OFF':
            self.ui.confirm_power_off()
        elif action == 'SAVE AND POWER OFF':
            if self.save_tracking(final=True): self.power_off_requested = True
        elif action == 'POWER OFF WITHOUT SAVE':
            self.power_off_requested = True
        self.last_render = None

    def save_tracking(self, final=False):
        # Save before shutting down any peripheral. A failed save keeps the
        # application alive, including the current minute's accumulator.
        try:
            self.drain_gps()
            extra=self.acq.pending_record() if final else None
            count=self.store.save(extra)
        except Exception as e:
            self.log_event('Track save failed:',e)
            self.ui.notify('TRACK SAVE FAILED','Not powered off. '+str(e))
            return False
        self.log_event('Track saved:',count,'new records')
        if not final: self.ui.notify('TRACK SAVED','%d new records'%count)
        return True

    def gps_status(self):
        if not self.gnss_enabled: return 'GPS: STANDBY' if getattr(self,'gnss_standby',False) else 'GPS: OFF'
        with self.gps.lock:
            if self.last_nmea is None or ticks_diff(ticks_ms(),self.last_nmea)>5000:
                return 'GPS: no data'
            return 'GPS: '+('FIX' if self.gps.quality else 'no fix')

    def nav_text(self):
        with self.gps.lock:
            g = self.gps
            mode = g.nav_mode()
            if mode != 'NO': return mode
            if g.last_fix_ms is None: return 'NO'
            return age_text(g.uptime()-g.last_fix_ms)+' ago'

    def battery_pct(self):
        if self.battery is None: return '--'
        return '%d%%' % min(100,max(0,round(100*(self.battery-C.BATTERY_EMPTY)/(C.BATTERY_FULL-C.BATTERY_EMPTY))))

    def lora_lines(self):
        now = self.gps.uptime()
        result=[]
        for m in reversed(self.messages):
            if m[5] is not None: age=age_text(now-m[5])
            else:
                epoch=self.epoch(); age=age_text((epoch-m[6])*1000) if valid(epoch) and epoch>=m[6] else '?age'
            result.append('%s \"%s\" [%g dB]'%(age,m[1],m[3]))
        return result

    def gps_stats(self):
        with self.gps.lock:
            g = self.gps
            hd = '--' if g.hdop is None else '%.1f' % g.hdop
            vd = '--' if g.vdop is None else '%.1f' % g.vdop
            sats = '--' if g.sats is None else str(g.sats)
            return hd, vd, sats

    def mode(self):
        mode = self.gps.nav_mode()
        return mode if mode in ('2D','3D') else 'NONE' if mode == 'NO' else 'FIX'

    def sat_count(self):
        with self.gps.lock:
            used = self.gps.sats if self.gps.nav_mode() != 'NO' else 0
            return '%s/%d' % ('--' if used is None else used, len(self.gps.satellite_rows()))

    def svc_text(self):
        names = {'daytime':'DAYT','time':'TIME','lora':'LORA','nmea':'NMEA','http':'HTTP','ntp':'NTP'}
        active = {kind for _,kind in self.services.listeners + self.services.udp} if self.services else set()
        if self.ntp_worker and self.ntp_worker.running: active.add('ntp')
        return ' '.join(names[k] for k in ('daytime','time','lora','nmea','http','ntp') if k in active) or 'OFF'

    def battery_status(self):
        return '--' if self.battery is None else '%.2fV %s' % (self.battery,self.battery_pct())

    def epoch(self):
        us=self.gps.clock.now_us()
        return 0 if us is None else unix_seconds(us//1000000)

    def live_position(self):
        with self.gps.lock:
            g=self.gps
            return (g.nav_mode()!='NO' and g.fix_observation is not None and g.motion_ms is not None
                    and g.uptime()-g.motion_ms<=5000 and g.last_rmc_epoch is not None
                    and g.fix_observation['time']==unix_seconds(g.last_rmc_epoch))

    def position_record(self):
        return self.position.record

    def position_text(self):
        with self.gps.lock:
            r=self.position_record()
            if r is None: return self.gps.position()
            return '%s %s %.0fM' % (hemisphere(r['lat'],'NS'),hemisphere(r['lng'],'EW'),r['alt'])

    def fix_text(self):
        r=self.position_record()
        return stamp(r['time']) if r else '--'

    def nav_lines(self):
        return self.position_text().split(' ') if self.position_text()!='No position' else ['No position']

    def nav_velocity(self):
        r=self.position_record()
        speed=r.get('speed_kmh') if r and self.live_position() else None
        return 'V: '+('--' if speed is None else '%.1f km/h'%speed)

    def radio_lines(self):
        if getattr(self,'rf',None):
            tx, rx, sf, bw, cr = self.rf
            lines = ['RX %g MHz' % (rx/1000000), 'TX %g MHz' % (tx/1000000), '%g kHz SF%d CR4/%d' % (BW_HZ[bw]/1000,sf,cr+4)]
        else:
            lines = ['RF config invalid']
        try:
            drive, dbm, mw = getattr(self,'tx_power',None) or power_settings(C, getattr(self,'board',None))
            lines.extend(['PWR: ~%ddBm / ~%gmW' % (dbm,round(mw,1)),
                          'OUT / ERP (est.)', 'N:%d A:%d' % (C.LORA_NETID,C.LORA_ADDR),
                          'DRV: %+d dBm' % drive])
        except (ValueError, TypeError, OverflowError):
            lines.append('PWR: invalid config')
        state = self.radio_status + (' TX OFF' if not C.LORA_TX_ENABLED or getattr(self,'tx_power_error',None) else '')
        return lines + ['STATE: '+state]

    def frame_lines(self, body='ecef'):
        data=self.position.ecef() if body=='ecef' else self.position.eci()
        xyz, speed = data[body], data[body+'_speed_kmh']
        if data['time'] is None: return ['Need position + altitude']
        if xyz is None: return ['Need valid date']
        return ['X=%.3f km'%xyz['x'], 'Y=%.3f km'%xyz['y'], 'Z=%.3f km'%xyz['z'],
                'V: '+('--' if speed is None else '%.0fkm/h'%speed)]

    def astro_lines(self,body='sun'):
        data=self.position.sun() if body=='sun' else self.position.moon()
        lines=[] if body=='moon' else ['UTC   TIME   AZ    EL']
        for k in ('rise','high','set','now'):
            r=data[k]
            if r['time'] is None: lines.append('%-4s --:--  ---   ---'%k.upper())
            else: lines.append('%-4s %s %5.1f %5.1f'%(k.upper(),stamp(r['time'])[11:16],r['azimuth'],r['elevation']))
        if body=='moon':
            age=data['age']; d=age['days']; pct=age['percent']
            lines.append('AGE: '+('--' if d is None else '%.1fd'%d)+('' if pct is None else ' %.0f%%'%pct))
            lines.append('NEW: '+(stamp(data['new'])[:10] if data['new'] else '--'))
            lines.append('FULL: '+(stamp(data['full'])[:10] if data['full'] else '--'))
        else: lines.append('Az/El in degrees')
        return lines

    def time_lines(self):
        with self.gps.lock:
            g=self.gps; c=g.clock
            tick=g.pps.poll()
            age='--' if c.last_sample_us is None else age_text((tick-c.last_sample_us)//1000)
            def us(v): return '--' if v is None else '%d'%v
            extra=g.gga_latency_ns if g.gga_latency_ns is not None else g.calibration_ns
            pps=c.pps_jitter.us
            serial=c.nmea_jitter.us
            latency=None if g.gga_latency_jitter_ns is None else g.gga_latency_jitter_ns//1000
            return ['SRC: '+g.clock_status()+' '+age,
                    'RATE: %.3f ppm'%(c.frequency_ppb/1000),
                    'WIRE: '+us(g.wire_delay_us)+' us',
                    'EXTRA: '+us(extra//1000)+' us'+(' *' if g.gga_latency_ns is not None else ''),
                    'PPS JIT: '+us(pps)+' us',
                    'NMEA JIT: '+us(serial if serial is not None else latency)+' us',
                    'DISP: %.3f ms'%(ntp_quality(g)[3]/1000000)]

    def page_text(self, page):
        g = self.gps
        if page == 13:
            log = getattr(self, 'log', None)
            return '\n'.join(log.lines()) if log and log.count else 'No log entries'
        if page == 12:
            with g.lock:
                return '\n'.join(self.time_lines()+list(g.pps.info())+
                    ['PPS latency samples: %d; rejected: %d'%(g.gga_latency_samples,g.gga_latency_rejected),
                     'NMEA latency jitter: '+('--' if g.gga_latency_jitter_ns is None else '%d us'%(g.gga_latency_jitter_ns//1000)),
                     'Phase residual: '+('--' if g.clock.phase_residual_us is None else '%+d us'%g.clock.phase_residual_us)])
        if page == 11:
            return '\n'.join(self.system2_lines())
        if page == 1:
            with g.lock:
                t = g.now()
                source = g.clock_status()
                return 'Time not available' if source=='WAIT' else t[11:]+'\n'+t[:10]+' UTC\nClock: '+source
        if page == 2:
            return '\n'.join(self.system1_lines())
        if page == 3:
            return '\n'.join(self.lora_lines()) or 'No LoRa messages'
        if page == 4:
            return '\n'.join(self.radio_lines()+([self.beacon.info()] if hasattr(self,'beacon') else []))
        if page == 5:
            return self.position_text()+'\n'+self.nav_velocity()+'\nLast fix: '+self.fix_text()+(' (last known)' if not self.live_position() and self.position_record() else '')+('\nManual: '+self.manual_result if getattr(self,'manual_result',None) else '')
        if page in (6,15):
            return '\n'.join(self.frame_lines('ecef' if page==6 else 'eci'))
        if page == 10: return '\n'.join(self.track_lines())
        if page in (9,14):
            body='sun' if page==9 else 'moon'
            return '\n'.join(self.astro_lines(body))
        if page == 7:
            hd,vd,_ = self.gps_stats()
            if self.mode() == 'NONE': hd = vd = '--'
            return 'MODE: %s SATS: %s\nHDOP: %s VDOP: %s\nLast fix: %s' % (self.mode(), self.sat_count(),hd,vd,self.fix_text()) + ('\nVelocity assumes stationary stored position' if not self.live_position() and self.position_record() else '') + ('\n'+self.gps_status() if not self.gnss_enabled else '')
        return '\n'.join(' '.join(sky_fields(row)) for row in g.satellite_rows()) or 'No satellites'

    def track_lines(self, compact=False):
        if not self.store: return ['Storage unavailable']
        try:
            rows=self.store.recent(6)
        except (OSError,ValueError):
            return ['Track unavailable']
        if not rows: return ['No tracking records']
        if not compact: return ['time,lat,lng,alt']+rows
        lines=[]
        for row in rows:
            try:
                t,a,b,h=row.split(',')
                # 25 tiny-font columns; signed decimal degrees, altitude m.
                line='%s%+.3f%+.3f %d'%(t[11:13]+t[14:16],float(a),float(b),round(float(h)))
                if len(line)>25:
                    line='%s%+.2f%+.2f %d'%(t[11:13]+t[14:16],float(a),float(b),round(float(h)))
                lines.append(line[:25])
            except (ValueError,TypeError):
                lines.append('Invalid track record')
        return ['UTC lat/lon alt(m)']+lines

    def oled_lines(self, page=None):
        if page is None: page = self.page
        if page == 13:
            log = getattr(self, 'log', None)
            return log.oled() if log and log.count else ['No log entries']
        if page == 12:
            return self.time_lines()
        if page == 11:
            return self.system2_lines()
        if page == 2:
            return self.system1_lines()
        if page == 3:
            lines = []
            for item in self.lora_lines():
                block = wrap([item.replace(' dB]',']')],25)
                if len(block)>7:
                    block = block[:7]; block[-1] = block[-1][:22]+'...'
                if len(lines)+len(block)>7: break
                lines.extend(block)
            return lines or ['No messages']
        if page == 4:
            return self.radio_lines()
        if page in (6,15):
            return self.frame_lines('ecef' if page==6 else 'eci')
        if page == 10: return self.track_lines(compact=True)
        if page in (9,14):
            return self.astro_lines('sun' if page==9 else 'moon')
        if page == 7:
            hd,vd,_ = self.gps_stats()
            if self.mode() == 'NONE': hd = vd = '--'
            return ['MODE: '+self.mode(), 'SATS: '+self.sat_count(),
                    'HDOP: '+hd, 'VDOP: '+vd, 'Last fix:', self.fix_text(), 'V: assumed stationary' if not self.live_position() and self.position_record() else '']
        return []

    def satellite_page(self):
        rows = self.gps.satellite_rows()
        pages = max(1, (len(rows)+6)//7)
        now_seconds = self.gps.uptime() // 1000
        part = now_seconds % pages
        return ('NAV SKY %d/%d' % (part+1,pages), rows[part*7:part*7+7])

    def header(self, title, status=''):
        self.oled.fill_rect(0,0,128,8,1)
        tiny_text(self.oled,title,1,1,color=0)
        if status:
            tiny_text(self.oled,status,128-5*len(status),1,color=0)

    def draw_satellites(self, title, rows):
        self.header(title)
        if not rows:
            tiny_text(self.oled,'No satellites',0,12)
        for i, row in enumerate(rows[:7]):
            tiny_text(self.oled, ' '.join(sky_fields(row)), 1, 10+i*8)

    def draw_overlay(self):
        if self.ui.mode in ('menu','confirm'):
            self.header('SAVE TRACKING DATA?' if self.ui.mode=='confirm' else 'ACTIONS')
            choices=self.ui.choices()
            first = min(max(0,self.ui.index-3),max(0,len(choices)-4))
            for i, label in enumerate(choices[first:first+4],first):
                y = 12+(i-first)*11
                if i == self.ui.index:
                    self.oled.fill_rect(0,y-1,128,10,1)
                    tiny_text(self.oled,'> '+label,1,y,color=0)
                else:
                    tiny_text(self.oled,'  '+label,1,y)
            tiny_text(self.oled,'CLICK NEXT / HOLD SELECT',1,56)
        else:
            self.header(self.ui.title)
            for i, line in enumerate(wrap([self.ui.text],25)[:5]):
                tiny_text(self.oled,line,1,12+i*8)
            if self.ui.mode == 'notice':
                self.oled.fill_rect(50,54,28,10,1)
                tiny_text(self.oled,'[OK]',54,56,color=0)

    def display_due(self):
        if not self.oled:
            return False
        now = ticks_ms()
        age = ticks_diff(now, self.screen_activity)
        active = not self.screen_timeout or 0 <= age < self.screen_timeout*1000
        if self.screen_off:
            return active
        if not active:
            return True
        return (self.last_draw is None or self.last_render is None
                or self.last_render[0] != (self.ui.render_key() or self.page)
                or ticks_diff(now, self.last_draw) >= 1000)

    def wait_for_io(self):
        # Return the readiness results to the scheduler; never discard them.
        if (self.uart and not self.threaded_io) or self.services:
            return self.idle_poll.events(10, stable=True)
        sleep_ms(10)  # no input stream to wait on
        return ()

    def gps_fault(self, flags):
        self.log_event('GNSS UART poll error:', flags)
        self.gnss_enabled = False
        uart = self.uart
        self.uart = None
        if not self.threaded_io: self.idle_poll.unregister(uart)
        try: uart.deinit()
        except OSError: pass

    def draw(self, force=False):
        if not self.oled:
            return
        now = ticks_ms()
        age = ticks_diff(now,self.screen_activity)
        active = not self.screen_timeout or 0 <= age < self.screen_timeout*1000
        try:
            if self.screen_off and active:
                self.oled.poweron()
                self.screen_off = False
                force = True
            elif not self.screen_off and not active:
                self.oled.poweroff()
                self.screen_off = True
        except (OSError,AttributeError) as e:
            self.log_event('OLED power:',e)
            self.oled = None
            return
        if self.screen_off:
            return
        overlay = self.ui.render_key()
        page = overlay or self.page
        if (not force and self.last_render is not None and self.last_render[0] == page
                and self.last_draw is not None and ticks_diff(now,self.last_draw)<1000):
            return
        self.last_draw = now
        if overlay:
            lines = ()
        elif page == 8:
            lines = self.satellite_page()
        elif page == 1:
            with self.gps.lock:
                lines = (self.gps.now(),self.gps.clock_status())
        elif page == 5:
            status = 'LAST' if not self.live_position() and self.position_record() else ''
            lines = (self.nav_lines(), status, self.nav_velocity())
        else:
            lines = self.oled_lines(page)
        render = (page,lines)
        if not force and render==self.last_render:
            return
        try:
            self.oled.fill(0)
            if overlay:
                self.draw_overlay()
            elif page == 8:
                self.draw_satellites(*lines)
            elif page == 1:
                t,status = lines
                self.header('TIME',status)
                if status == 'WAIT': tiny_text(self.oled,'Time not available',5,26)
                else:
                    seven_segment(self.oled,t[11:],y=15)
                    big_nav_text(self.oled,t[:10],49)
            elif page == 5:
                lines,status,velocity=lines
                self.header('NAV',status)
                if lines==['No position']:
                    tiny_text(self.oled,'No position',0,24)
                else:
                    for i,line in enumerate(lines[:3]):
                        big_nav_text(self.oled,line,9+i*16)
                    tiny_text(self.oled,velocity,1,57)
            else:
                self.header(TITLES[page-1])
                for i,line in enumerate(wrap(lines,25)[:7]):
                    tiny_text(self.oled,line,1,10+i*8)
            self.oled.show()
            self.last_render = render
        except Exception as e:
            self.log_event('OLED error:', e)
            self.oled = None

    def service_tcp(self, sock, flags):
        if self.services:
            try: self.services.receive_tcp(sock, flags)
            except OSError as e:
                self.log_event('TCP error:',e); self.services.close(); self.services=None

    def service_udp(self, sock, flags):
        if self.services:
            try: self.services.receive_udp(sock, flags)
            except OSError as e:
                self.log_event('UDP error:',e); self.services.close(); self.services=None

    def service_ntp(self, sock, flags):
        self.service_udp(sock, flags)

    def measure_service_gap(self):
        now = ticks_us()
        if self.critical_tick is not None:
            gap = ticks_diff(now, self.critical_tick)
            if gap > self.critical_max_us: self.critical_max_us = gap
            if gap > 5000: self.critical_over_5ms += 1
            self.critical_count += 1
        self.critical_tick = now

    def run(self):
        self.log_event('FRD console running; Ctrl-C to stop')
        # Main thread owns all non-time-critical application work.
        def timed(name, job, *args):
            start = ticks_us()
            try:
                return job(*args)
            except OSError as e:
                self.log_event(name + ' IO:', e)
            finally:
                record_performance(self.performance[name], start)

        error_flags = select.POLLERR | select.POLLHUP | getattr(select, 'POLLNVAL', 0)
        last_second = None
        try:
            if self.threaded_io and self.uart:
                self.gps_worker = self.start_worker('gnss', lambda w: gnss_loop(w,self), self.gps_totals)
                self.log_event('GNSS worker ready')
            while True:
                loop_start = ticks_us()
                events = timed('wait', self.wait_for_io)
                self.measure_service_gap()
                if self.threaded_io:
                    if self.gps_worker and not self.gps_worker.running and self.uart:
                        self.gps_worker.stop()
                        self.gps_fault(self.gps_worker.error or 'worker exited')
                    timed('gps_dispatch', self.drain_gps)
                # Time-sensitive input before other socket work; stable events
                # may refer to a socket closed by an earlier handler.
                for event in events or ():
                    stream, flags = event[0], event[1]
                    if not self.threaded_io and self.services and self.services.udp_kind.get(stream) == 'ntp':
                        timed('ntp', self.service_ntp, stream, flags)
                for event in events or ():
                    stream, flags = event[0], event[1]
                    if not self.threaded_io and stream is self.uart:
                        if flags & error_flags:
                            timed('gps', self.gps_fault, flags)
                        elif flags & select.POLLIN:
                            timed('gps', self.read_gps)
                for event in events or ():
                    stream, flags = event[0], event[1]
                    if self.services:
                        kind = self.services.udp_kind.get(stream)
                        if kind is not None and kind != 'ntp':
                            timed('udp', self.service_udp, stream, flags)
                        elif self.services.owns_tcp(stream):
                            timed('tcp', self.service_tcp, stream, flags)
                now = ticks_ms()
                if self.radio and self.radio.ready(now):
                    timed('radio', self.read_radio)
                self.button_dispatch()
                if self.power_off_requested:
                    break
                if self.display_due():
                    timed('display', self.draw)
                now = ticks_ms()
                if last_second is None or ticks_diff(now,last_second)>=1000:
                    last_second = now
                    # Extend wrapping counters even without GPS/network traffic.
                    timed('pps', self.gps.uptime)
                    if self.wifi_mode != 'OFF' or self.auto_wifi_off:
                        timed('wifi', self.wifi, now)
                    if self.services:
                        self.services.expire(now)
                    if self.beacon.interval and not self.beacon.error:
                        timed('beacon', self.beacon_poll)
                now = ticks_ms()
                if (self.adc_started is not None and ticks_diff(now,self.adc_started)>=5
                    or self.adc_started is None and (self.last_bat is None or ticks_diff(now,self.last_bat)>=10000)):
                    timed('battery', self.battery_sample, now)
                record_performance(self.performance['loop'], loop_start)
        finally:
            self.shutdown()
        if self.power_off_requested:
            self.power_off()

    def shutdown(self):
        # Independently attempt each cleanup even if another peripheral fails.
        def close(name, fn, *args):
            try: fn(*args)
            except Exception as e: self.log_event(name+' shutdown:', e)
        close('Button', self.button.close)
        self.stop_ntp()
        if self.gps_worker: self.gps_worker.stop()
        if self.services:
            close('Network', self.services.close)
        if self.radio:
            close('Radio', self.radio.close)
            if self.power_off_requested:
                close('Radio sleep', self.radio.sleep)
        close('PPS', self.gps.pps.close)
        close('WiFi', self.wlan.active, False)
        close('WiFi AP', self.ap.active, False)
        if self.uart:
            if not self.threaded_io: close('UART poll', self.idle_poll.unregister, self.uart)
            close('UART', self.uart.deinit)
        if hasattr(self, 'gps_wake'):
            close('GNSS standby', self.gps_wake.value, 0)
        if hasattr(self, 'gps_power'):
            close('GNSS power', self.gps_power.value, 1)
        self.log_event('Stopped')

    def power_off(self):
        # No timed or USER-button wake is configured. RESET/power cycle
        # restarts the application. This is deep sleep, not a physical cutoff.
        if self.oled:
            try: self.oled.poweroff()
            except Exception as e: self.log_event('OLED shutdown:', e)
        self.board.disable_fem(Pin)
        if hasattr(self, 'adc_enable'):
            self.adc_enable.value(1-self.board.adc_active)
        self.vext.value(1)
        # Keep active-low peripheral supplies disabled during deep sleep.
        try:
            import esp32
            for name, level in (('vext', 1), ('gps_power', 1), ('gps_wake', 0),
                                ('adc_enable', 1-self.board.adc_active)):
                pin = getattr(self, name, None)
                if pin is not None:
                    pin.init(Pin.OUT, value=level, hold=True)
            if self.board.fem:
                for gpio in (2, 5, 7):
                    Pin(gpio, Pin.OUT, value=0, hold=True)
            if self.radio:
                self.radio.cs.init(Pin.OUT, value=1, hold=True)
                self.radio.rst.init(Pin.OUT, value=1, hold=True)
            esp32.gpio_deep_sleep_hold(True)
        except (AttributeError, TypeError, ValueError, OSError) as e:
            self.log_event('Deep sleep GPIO hold unavailable:', e)
        self.log_event('Power off: deep sleep; RESET to restart')
        machine.deepsleep()


def run():
    App().run()
