"""NMEA parsing, volatile UTC correction and last valid position."""
import time
from sync import RLock, guarded
import struct
from timebase import (Clock, Jitter, ScalarKalman, NS, US, PRECISION,
                      LATENCY_INITIAL_SIGMA_US, LATENCY_UNCALIBRATED_SIGMA_US,
                      LATENCY_PROCESS_US2)
import math
from gnss_data import GNSSData
from ppsclock import PPSClock

GSV_TALKERS = {"$GPGSV": "G", "$BDGSV": "C", "$GBGSV": "C", "$GLGSV": "R", "$GQGSV": "J", "$GAGSV": "E", "$GIGSV": "I", "$GNGSV": "N"}
GSV_TTL = 15_000

def command(body):
    check = 0
    for c in body:
        check ^= ord(c)
    return ("$%s*%02X\r\n" % (body, check)).encode()

def satellite_rank(row):
    return (-(row[4] if row[4] is not None else -1),
            -(row[2] if row[2] is not None else -1), row[0], row[1])


def satellite_fields(sat):
    system, prn, elev, az, snr = sat
    return ("%s%02dA%s" % (system, prn, "---" if az is None else "%03d" % az),
            "E%sS%s" % ("--" if elev is None else "%02d" % elev, "--" if snr is None else "%02d" % snr))


def checksum_ok(line):
    if not line.startswith('$') or '*' not in line:
        return False
    body, check = line[1:].rsplit('*', 1)
    if len(check) != 2:
        return False
    value = 0
    for c in body:
        value ^= ord(c)
    try:
        return value == int(check, 16)
    except ValueError:
        return False


def coord(value, direction, axis=None):
    # NMEA encodes unsigned degrees/minutes; hemisphere supplies the sign.
    if not value or value[0] in '+-' or direction not in ('N','S','E','W'):
        raise ValueError('coordinate')
    if axis is not None and direction not in axis:
        raise ValueError('coordinate axis')
    # Split degrees before conversion to avoid rounding large ddmm.mmmm
    # values on single-precision MicroPython builds.
    whole, dot, frac = value.partition('.')
    if not whole.isdigit() or len(whole)<3 or (dot and not frac.isdigit()):
        raise ValueError('coordinate syntax')
    deg = int(whole[:-2]); minutes = float(whole[-2:]+(dot+frac if dot else ''))
    limit = 90 if direction in ('N','S') else 180
    if not 0 <= minutes < 60 or deg > limit or (deg == limit and minutes != 0):
        raise ValueError('coordinate range')
    v = deg + minutes/60
    v = -v if direction in ('S','W') else v
    return struct.unpack('<f', struct.pack('<f', v))[0]


def hemisphere(value, axis):
    return '%.6f%s' % (abs(value), axis[0] if value >= 0 else axis[1])


def nmea_time(t):
    if len(t)<6 or not t[:6].isdigit(): raise ValueError('time')
    h,m,s=int(t[:2]),int(t[2:4]),int(t[4:6])
    if not (0<=h<24 and 0<=m<60 and 0<=s<60): raise ValueError('time')
    fraction=0
    if len(t)>6:
        if t[6]!='.' or not t[7:].isdigit(): raise ValueError('fraction')
        fraction=int((t[7:]+'000000000')[:9])
    return h,m,s,fraction


def nmea_epoch(f, kind):
    h,m,s,fraction=nmea_time(f[1])
    if kind=='ZDA':
        day,mo,year=int(f[2]),int(f[3]),int(f[4])
    else:
        d=f[9]
        if len(d)!=6 or not d.isdigit(): raise ValueError('date')
        day,mo,year=int(d[:2]),int(d[2:4]),2000+int(d[4:6])
    if not (2020<=year<2100 and 1<=mo<=12 and 1<=day<=31): raise ValueError('date')
    epoch=time.mktime((year,mo,day,h,m,s,0,0))
    if time.gmtime(epoch)[:6]!=(year,mo,day,h,m,s): raise ValueError('date')
    return epoch, fraction


def utc_text(t):
    return '%04d-%02d-%02dT%02d:%02d:%02d' % t[:6]


class GNSS:
    def __init__(self, pps_shift=0, gps_baud=9600, calibration_ms=0, first="GNGGA", precision=PRECISION):
        self.lock = RLock()
        self.pps = PPSClock(pps_shift)
        self.clock = Clock(self.pps, precision=precision)
        self.first = first.upper().lstrip("$")
        if len(self.first)!=5 or not self.first.endswith("GGA"):
            raise ValueError("FIRST_SENTENCE must identify a GGA sentence")
        self.diagnostics = GNSSData()
        self.gsa = {}
        self.date_source = None
        self.sample_sod_us = None
        self.wire_delay_us = None
        if type(gps_baud) is not int or gps_baud <= 0:
            raise ValueError('GPS_BAUD must be a positive integer')
        if type(calibration_ms) is not int or not -1000 <= calibration_ms <= 1000:
            raise ValueError('GPS_TIME_CALIBRATION_MS must be an integer from -1000 to 1000')
        self.gps_baud = gps_baud
        self.calibration_ns = calibration_ms*1000000  # manual fallback, not added twice
        self.gga_latency_ns = None  # calibrated extra delay after UART serialization
        self.gga_latency_jitter_ns = None
        self.gga_latency_samples = 0
        self.gga_latency_rejected = 0
        self._latency_jitter = Jitter()
        self._latency_filter = ScalarKalman(variance=LATENCY_INITIAL_SIGMA_US**2,
                                            process=LATENCY_PROCESS_US2)
        self._latency_tick = None
        self.latency_measurement_sigma_us = LATENCY_INITIAL_SIGMA_US
        self._gga_time = None  # (HHMMSS, fraction, received ticks, wire delay ns, fixed, PPS edge)
        self._dated_time = None  # (epoch, HHMMSS, received ticks, RMC status or None)
        self.gga_second = None
        self.gga_fix_second = None
        self.rmc_second = None
        self.synced = False
        self.coarse = False
        self.lat = self.lon = self.alt = None
        self.geoid = None
        self.cartesian_fix = None  # coherent GGA position and ellipsoid height
        self.cartesian_ms = None
        self.fix_observation = None
        self.speed_knots = self.course = self.motion_ms = None
        self.last_fix = None
        self.sats = None
        self.quality = 0
        self.latest = {}
        self.gsv = {}  # (system, signal ID): (completion ticks, rows, raw sentences)
        self._gsv_pending = {}
        self.last_rmc_epoch = None
        self.bad = 0
        self.fix_mode = 1
        self.hdop = self.vdop = None
        self.last_gsa_ms = None
        self.last_fix_ms = None
        self.last_sync_ms = None
        self.last_clock_sample = None

    @guarded
    def set_baud(self, baud, invalidate=False):
        if type(baud) is not int or baud <= 0:
            raise ValueError('invalid GNSS baud')
        if baud == self.gps_baud and not invalidate:
            return
        self.gps_baud = baud
        # Receiver output scheduling can change with baud. Do not mix
        # calibration samples or frequency baselines across a transition.
        self.gga_latency_ns = self.gga_latency_jitter_ns = None
        self.gga_latency_samples = self.gga_latency_rejected = 0
        self._latency_jitter = Jitter()
        self._latency_filter = ScalarKalman(variance=LATENCY_INITIAL_SIGMA_US**2,
                                            process=LATENCY_PROCESS_US2)
        self._latency_tick = None
        self.latency_measurement_sigma_us = LATENCY_INITIAL_SIGMA_US
        self.wire_delay_us = None
        self._gga_time = self._dated_time = None
        self.last_clock_sample = None
        self.pps.reset()
        c = self.clock
        c.nmea_jitter = Jitter()
        c._source_sample.pop('NMEA',None)
        c._frequency_window = None
        # Retain oscillator history and extrapolated UTC, but never serve a
        # pre-change reference as synchronized NTP.
        state = c.state
        if state[0] is not None:
            c.state = state[:4]+('HOLDOVER',)+state[5:]
        self.synced = self.coarse = False

    def uptime(self):
        return self.pps.poll()//1000

    @guarded
    def nav_mode(self):
        now=self.uptime()
        if self.last_fix_ms is None or now-self.last_fix_ms>5000 or not self.quality:
            return 'NO'
        if self.last_gsa_ms is not None and now-self.last_gsa_ms <= 5000:
            mode = max([x[1] for x in self.gsa.values() if now-x[0]<=5000] or [1])
            return {2:'2D', 3:'3D'}.get(mode, 'NO')
        return 'FIX'  # GGA alone cannot distinguish 2D and 3D.

    def now_ns(self):
        return self.clock.now_ns()

    def now(self):
        us = self.clock.now_us()
        return "---- -- --T--:--:--" if us is None else utc_text(time.gmtime(us // US))

    def hhmm(self):
        return self.now()[11:16]

    def clock_status(self):
        state = self.clock.state
        if state[0] is None: return 'WAIT'
        if self.pps.poll()-state[3] > 2*US: return 'HOLDOVER'
        return state[4]

    @guarded
    def serial_label(self):
        mode = self.nav_mode()
        if mode in ('2D','3D'): return 'GNSS '+mode
        return 'NMEA SAT' if self.signal_count() else 'NMEA'

    @guarded
    def signal_count(self):
        # Reception, not a navigation validity test; nonempty C/N0 as in v3.
        now=time.ticks_ms()
        seen=set()
        for stamp,rows,_ in self.gsv.values():
            if time.ticks_diff(now,stamp)<=GSV_TTL:
                for row in rows:
                    if row[4] is not None: seen.add(row[:2])
        return len(seen)

    def _date_sample(self, epoch, tod, received_us, status=None, fraction=0, wire_bytes=0):
        self._dated_time = (epoch, tod, received_us, status)
        self._apply_gga_time()
        # A dated RMC/ZDA is sufficient to display UTC at boot, even if the
        # configured first GGA is missing or arrives later. It is not a
        # qualified NTP reference: preceding receiver sentences can introduce
        # unknown latency. Normal first-GGA timing takes over when available.
        if self.clock.anchor_us is None:
            wire = wire_bytes*10*US//self.gps_baud
            self.clock.update(epoch*US+fraction//1000+wire+self.calibration_ns//1000,
                              received_us,'NMEA')
            self.wire_delay_us = wire
            self.sample_sod_us = (epoch%86400)*US+fraction//1000
            self.last_sync_ms = self.uptime()

    def _learn_latency(self, latency_us, tick=None):
        # Learn receiver/host latency beyond UART serialization. Only accepted
        # PPS pairs update the calibration and its measurement-noise estimate.
        if tick is None: tick = self.pps.poll()
        if self._latency_tick is not None and tick <= self._latency_tick:
            return
        kf = self._latency_filter
        if self._latency_tick is None:
            kf.reset(latency_us, LATENCY_INITIAL_SIGMA_US**2)
        else:
            dt = (tick-self._latency_tick)/US
            sigma = self._latency_jitter.measurement_sigma(
                LATENCY_INITIAL_SIGMA_US,self.clock.precision_us)
            r = sigma*sigma
            error = latency_us-kf.value
            predicted = kf.predicted_variance(dt)
            if self.gga_latency_samples >= 8 and abs(error) > max(100000,6*math.sqrt(predicted+r)):
                self.gga_latency_rejected += 1
                return
            kf.predict(dt)
            kf.update(latency_us, r)
            self._latency_jitter.observe(int(round(error)))
            self.latency_measurement_sigma_us = sigma
        self._latency_tick = tick
        self.gga_latency_ns = int(round(kf.value*1000))
        self.gga_latency_samples += 1
        self.gga_latency_jitter_ns = None if self._latency_jitter.us is None else self._latency_jitter.us*1000

    def latency_sigma_us(self, tick):
        # This is uncertainty in the calibrated *mean delay*, not RMS noise
        # of individual PPS/UART observations. Before any independent PPS
        # observation the unknown absolute bias remains unobservable.
        if self._latency_tick is None:
            return LATENCY_UNCALIBRATED_SIGMA_US
        dt = max(0,tick-self._latency_tick)/US
        return math.sqrt(self._latency_filter.predicted_variance(dt))

    def latency_diagnostics(self, tick):
        if self._latency_tick is None:
            return None
        dt = max(0, tick-self._latency_tick)/US
        kf = self._latency_filter
        result = kf.diagnostics()
        result.update(age_seconds=dt, predicted_sigma_us=self.latency_sigma_us(tick),
                      measurement_sigma_us=self.latency_measurement_sigma_us,
                      rejected=self.gga_latency_rejected)
        return result

    def _apply_gga_time(self):
        # The late RMC/ZDA supplies date; the GGA receipt supplies phase.
        if self._gga_time is None or self._dated_time is None: return
        tod, fraction, received, delay, fixed, edge = self._gga_time
        epoch, dated_tod, dated_received, status = self._dated_time
        if tod != dated_tod or abs(dated_received-received)>2500000: return
        if self.last_clock_sample == received: return
        now = self.pps.poll()
        if not 0 <= now-received <= 2000000: return
        label = self.serial_label()
        # The GGA time of day may be available even without a navigation fix.
        wire = delay//1000
        fraction_us = fraction//1000
        calibrated = self.gga_latency_ns is not None
        extra = (self.gga_latency_ns if calibrated else self.calibration_ns)//1000
        serial = epoch*US + fraction_us + wire + extra
        uncertainty = int(math.ceil(3*self.latency_sigma_us(received)))
        self.wire_delay_us = wire
        self.sample_sod_us = (epoch%86400)*US+fraction_us
        # Pair the nominal GGA epoch with its preceding pulse. Check the
        # physical serial latency independently of PPS_SECOND_SHIFT.
        plausible = (edge is not None and fraction<=10000000 and label!='NMEA'
                     and -250000 <= received-edge-fraction_us-wire <= 250000)
        if plausible and self.pps.pair(epoch, edge) and self.pps.fresh():
            dt = received-edge
            correction = dt*self.clock.frequency_ppb//1000000000
            serial = (epoch+self.pps.shift)*US + dt + correction
            self._learn_latency(self.pps.shift*US+dt+correction-fraction_us-wire, received)
            label = 'PPS'
            # No arbitrary PPS dispersion floor: its observation noise is
            # represented by the phase covariance. Constant callback bias
            # cannot be measured by this filter and needs external validation.
            uncertainty = 0
        elif not plausible:
            self.pps.reset()
        if self.clock.update(serial, received, label, uncertainty):
            self.last_clock_sample = received
            self.last_sync_ms = self.uptime()
            self.synced = label!='NMEA'

    @guarded
    def sentence(self, line, received_us=None, wire_bytes=None):
        if received_us is None:
            received_us = time.ticks_us()
        receipt = self.pps.receipt_us(received_us)
        if wire_bytes is None:
            wire_bytes = len(line)+2  # default NMEA CRLF framing for direct callers
        # Keep raw GGA/RMC as before. GPGSV is assembled separately.
        ident = line.split(',', 1)[0]
        if len(ident) == 6 and ident.startswith('$') and ident[-3:] in ('GGA','RMC'):
            self.latest[ident[-3:]] = line
        if not checksum_ok(line):
            self.bad += 1
            return
        f = line.split('*', 1)[0].split(',')
        kind = f[0][-3:]
        if len(f[0])!=6 or not f[0][1:].isalpha(): return
        try:
            if kind != 'GSV': self.diagnostics.parse([f[0][1:].encode()]+[x.encode() for x in f[1:]])
            if f[0] in GSV_TALKERS:
                self._collect_gsv(f, line)
            elif kind == 'ZDA' or (kind == 'RMC' and f[2] == 'V'):
                epoch, fraction = nmea_epoch(f,kind)
                self.date_source = f[0][1:]
                self._date_sample(epoch, f[1][:6], receipt, 'V' if kind=='RMC' else None, fraction, wire_bytes)
            elif kind == 'RMC' and f[2] == 'A':
                epoch, fraction = nmea_epoch(f,kind)
                t=f[1]
                self.date_source = f[0][1:]
                self._date_sample(epoch, t[:6], receipt, 'A', fraction, wire_bytes)
                lat, lon = coord(f[3], f[4], 'NS'), coord(f[5], f[6], 'EW')
                self.last_rmc_epoch = epoch
                self.lat, self.lon = lat, lon
                self.speed_knots = self.course = None
                try:
                    speed = float(f[7]) if f[7] else None
                    course = float(f[8]) if f[8] else None
                    if speed is not None and 0 <= speed < 10000:
                        self.speed_knots = speed
                    if course is not None and 0 <= course <= 360:
                        self.course = course
                except ValueError:
                    pass
                self.motion_ms = self.uptime()
                self.rmc_second = t[:6]
                self.record_fix()
                self.last_fix = self.now()
                self.last_fix_ms = self.uptime()
            elif kind == 'GGA':
                quality = int(f[6] or 0)
                self.quality = quality
                if not f[1]:
                    self._gga_time = None
                    return
                _,_,_,fraction = nmea_time(f[1])
                if quality < 0: raise ValueError('quality')
                if quality > 0:
                    lat, lon = coord(f[2], f[3], 'NS'), coord(f[4], f[5], 'EW')
                self.quality = quality
                self.gga_second = f[1][:6]
                self.gga_fix_second = None
                # Preserve the first valid GGA of a measurement epoch.
                if f[0][1:] == self.first:
                    delay = wire_bytes*10*NS//self.gps_baud
                    self._gga_time = (self.gga_second, fraction, receipt, delay,
                                      self.quality>0, self.pps.sample(receipt))
                self._apply_gga_time()
                self.sats = int(f[7] or 0)
                self.hdop = float(f[8]) if f[8] else None
                if self.quality > 0:
                    self.lat, self.lon = lat, lon
                    self.alt = float(f[9]) if f[9] and f[10] == 'M' else None
                    self.geoid = float(f[11]) if len(f)>12 and f[11] and f[12]=='M' else None
                    if self.alt is not None:
                        self.cartesian_fix = (lat,lon,self.alt,self.geoid)
                        self.cartesian_ms = self.uptime()
                        self.gga_fix_second = self.gga_second
                        self.record_fix()
                    else:
                        self.cartesian_fix = None
                    self.last_fix = self.now()
                    self.last_fix_ms = self.uptime()
            elif kind == 'GSA':
                mode = int(f[2])
                now = self.uptime()
                key = (f[0], f[18] if len(f)>18 else '')
                self.gsa[key] = (now, mode)
                self.fix_mode = max(x[1] for x in self.gsa.values() if now-x[0]<=5000)
                self.last_gsa_ms = now
                self.hdop = float(f[16]) if f[16] else None
                self.vdop = float(f[17]) if f[17] else None
        except (ValueError, IndexError, OverflowError, OSError):
            self.bad += 1

    def record_fix(self):
        # Join the UTC date from RMC to the coherent GGA observation, either order.
        if (self.gga_fix_second is not None and self.gga_fix_second==self.rmc_second
                and self.quality>0 and self.cartesian_fix is not None
                and self.last_rmc_epoch is not None and self.motion_ms is not None
                and self.cartesian_ms is not None and abs(self.motion_ms-self.cartesian_ms)<=5000):
            from scheduler import unix_seconds
            a,b,h,geoid=self.cartesian_fix
            row={'time':unix_seconds(self.last_rmc_epoch),'lat':a,'lng':b,'alt':h,
                 'speed_kmh':None if self.speed_knots is None else self.speed_knots*1.852,
                 'course_deg':self.course}
            if geoid is not None: row['geoid']=geoid
            self.fix_observation=row

    def _collect_gsv(self, f, line):
        # NMEA 4.x optionally appends a signal ID after the satellite groups.
        total, part, count = int(f[1]), int(f[2]), int(f[3])
        if not (1 <= part <= total <= 32 and 0 <= count <= 128):
            raise ValueError('GSV sequence')
        fields = f[4:]
        if len(fields) % 4 == 1:
            signal = fields[-1]
            fields = fields[:-1]
        elif len(fields) % 4 == 0:
            signal = ''
        else:
            raise ValueError('GSV fields')
        system = GSV_TALKERS[f[0]]
        key = (system, signal)
        now = time.ticks_ms()
        if part == 1:
            self._gsv_pending[key] = (total, count, now, [], [])
        pending = self._gsv_pending.get(key)
        if pending is None:
            return
        expected, num, started, rows, lines = pending
        if (total != expected or count != num or part != len(lines)+1 or
                time.ticks_diff(now, started) > GSV_TTL):
            self._gsv_pending.pop(key, None)
            return
        for i in range(0, len(fields), 4):
            prn, elev, az, snr = fields[i:i+4]
            if not prn:
                continue
            prn = int(prn)
            if not 1 <= prn <= 999:
                raise ValueError('GSV PRN')
            # L76K uses GLONASS IDs 65..88; display slot IDs 01..24.
            if system == 'R' and 65 <= prn <= 88:
                prn -= 64
            label = 'J' if system == 'G' and 193 <= prn <= 197 else system
            elev = int(elev) if elev else None
            az = int(az) if az else None
            snr = int(snr) if snr else None
            if ((elev is not None and not 0 <= elev <= 90) or
                (az is not None and not 0 <= az <= 359) or
                (snr is not None and not 0 <= snr <= 99)):
                raise ValueError('GSV satellite values')
            rows.append((label, prn, elev, az, snr))
        lines.append(line)
        if part == total:
            if len(rows) == count:
                self.gsv[key] = (now, rows, lines)
                for n, raw in enumerate(lines):
                    fields = [x.encode() for x in raw[1:].split('*',1)[0].split(',')]
                    self.diagnostics.gsv(fields,(fields[0],signal.encode()),n+1,signal.encode(),len(fields)-4)
            self._gsv_pending.pop(key, None)

    @guarded
    def satellite_rows(self):
        now = time.ticks_ms()
        best = {}
        for key in list(self.gsv):
            stamp, rows, _ = self.gsv[key]
            if time.ticks_diff(now, stamp) > GSV_TTL:
                del self.gsv[key]
                continue
            for row in rows:
                ident = row[:2]
                old = best.get(ident)
                if old is None or satellite_rank(row) < satellite_rank(old):
                    best[ident] = row
        for key in list(self._gsv_pending):
            if time.ticks_diff(now, self._gsv_pending[key][2]) > GSV_TTL:
                del self._gsv_pending[key]
        return sorted(best.values(), key=satellite_rank)

    @guarded
    def raw_gsv(self):
        self.satellite_rows()  # expire stale reports
        return [line for key in sorted(self.gsv) for line in self.gsv[key][2]]

    @guarded
    def position(self):
        if self.lat is None or self.lon is None:
            return 'No position'
        return '%s %s %s' % (hemisphere(self.lat,'NS'), hemisphere(self.lon,'EW'),
            ('%.0fM' % self.alt) if self.alt is not None else '--M')
