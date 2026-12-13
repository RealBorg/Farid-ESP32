"""Perl-compatible NMEA diagnostics, with exact integer-based timing JSON."""
import json

US = 1000000


def text(v):
    if not v or any(c > 127 for c in v):
        return None
    return v.decode('ascii')


def number(v):
    if not v:
        return None
    s = v[1:] if v[:1] in (b'+', b'-') else v
    parts = s.split(b'.')
    if len(parts) > 2 or not any(parts) or any(p and not p.isdigit() for p in parts):
        return None
    try:
        # Avoid non-finite values in JSON and unreasonable input magnitudes.
        if len(v) > 24:
            return None
        return float(v) if len(parts) == 2 else int(v)
    except (ValueError, OverflowError):
        return None


def coordinate(v, direction, axis):
    digits, limit = (2, 90) if axis == 'lat' else (3, 180)
    if direction not in ((b'N', b'S') if axis == 'lat' else (b'E', b'W')):
        return None
    if len(v) < digits+2 or not v[:digits+2].isdigit():
        return None
    if len(v) > digits+2 and (v[digits+2:digits+3] != b'.' or not v[digits+3:].isdigit()):
        return None
    deg, mins = int(v[:digits]), number(v[digits:])
    if mins is None or mins >= 60 or deg > limit or (deg == limit and mins > 0):
        return None
    return round((deg+mins/60)*(-1 if direction in (b'S', b'W') else 1), 8)


def rmc_date(v):
    if len(v) != 6 or not v.isdigit():
        return None, None, None
    d, m, y = int(v[:2]), int(v[2:4]), int(v[4:])
    return y+(1900 if y >= 80 else 2000), m, d


# Field indices and names match gps_time2.pl.
FIELDS = {
    b'GGA': (('time',1), ('altitude_unit',10), ('geoid_unit',12), ('dgps_station',14)),
    b'GLL': (('time',5), ('status',6), ('mode',7)),
    b'GSA': (('mode',1),),
    b'RMC': (('time',1), ('status',2), ('date',9), ('magnetic_direction',11), ('mode',12), ('navigation_status',13)),
    b'VTG': (('mode',9),),
    b'ZDA': (('time',1),),
}
NUMBERS = {
    b'GGA': (('quality',6), ('satellites',7), ('hdop',8), ('altitude',9), ('geoid_separation',11), ('dgps_age',13)),
    b'GLL': (),
    b'GSA': (('fix',2), ('pdop',15), ('hdop',16), ('vdop',17), ('system_id',18)),
    b'RMC': (('speed_knots',7), ('course',8), ('magnetic_variation',10)),
    b'VTG': (('course_true',1), ('course_magnetic',3), ('speed_knots',5), ('speed_kmh',7)),
    b'ZDA': (('day',2), ('month',3), ('year',4), ('zone_hours',5), ('zone_minutes',6)),
}
POSITION = {b'GGA': 2, b'GLL': 1, b'RMC': 3}
# Normalize combined-talker GSA only; retain actual talkers and legacy GSA.
GSA_KEYS = {b'1': 'gpgsa', b'2': 'glgsa', b'3': 'gagsa', b'4': 'bdgsa'}


def decimal_us(value):
    """JSON number in seconds, without ever converting an epoch to float."""
    if value is None:
        return 'null'
    whole, frac = divmod(abs(value), US)
    return ('-' if value < 0 else '') + '%d.%06d' % (whole, frac)


class GNSSData:
    def __init__(self):
        self.data = {'gpgsv': {}, 'bdgsv': {}, 'glgsv': {}}
        self.bands = {}  # (talker, signal_id) -> per-SVID record
        self.txt_parts = {}

    def parse(self, f):
        kind = f[0][2:]
        if kind not in FIELDS and kind != b'TXT':
            return
        key = text(f[0].lower())
        if key is None:
            return
        # Missing fields are empty/null, including trailing optional fields.
        f = f + [b''] * max(0, 19-len(f)) if kind != b'TXT' else f
        if kind == b'TXT':
            if len(f) < 4 or not f[1].isdigit() or not f[2].isdigit():
                return
            total, part = int(f[1]), int(f[2])
            if not 1 <= part <= total <= 99:
                return
            if part == 1:
                self.data[key] = {}
                self.txt_parts[key] = (total, 1)
            if self.txt_parts.get(key) != (total, part):
                return
            self.data[key][str(part)] = {'type': number(f[3]), 'text': text(b','.join(f[4:]))}
            self.txt_parts[key] = (total, part+1)
            return
        record = {name: text(f[i]) for name, i in FIELDS[kind]}
        record.update({name: number(f[i]) for name, i in NUMBERS[kind]})
        if kind in POSITION:
            i = POSITION[kind]
            record['latitude'] = coordinate(f[i], f[i+1], 'lat')
            record['longitude'] = coordinate(f[i+2], f[i+3], 'lon')
        if kind == b'GSA':
            record['svids'] = [int(x) for x in f[3:15] if x.isdigit()]
            if key == 'gngsa':
                key = GSA_KEYS.get(f[18], key)
        if kind == b'RMC':
            record['year'], record['month'], record['day'] = rmc_date(f[9])
        self.data[key] = record

    def gsv(self, f, key, part, signal_id, remaining):
        """Called only for GSV parts accepted by the existing timing parser."""
        if part == 1:
            self.bands[key] = {}
        band = self.bands[key]
        for i in range(4, 4+(remaining//4)*4, 4):
            if not f[i].isdigit() or int(f[i]) <= 0:
                continue
            sat = {'elv': number(f[i+1]), 'az': number(f[i+2]), 'cno': number(f[i+3])}
            sig = number(signal_id)
            if sig is not None:
                sat['signal_id'] = sig
            band[str(int(f[i]))] = sat
        # Preserve the Perl talker -> SVID shape. Across signals retain the
        # strongest reported C/N0 for each SVID; expose every band separately.
        talker = text(f[0].lower())
        merged = {}
        for k, sats in self.bands.items():
            if k[0] != f[0]:
                continue
            for svid, sat in sats.items():
                old = merged.get(svid)
                if old is None or (sat['cno'] is not None and (old['cno'] is None or sat['cno'] > old['cno'])):
                    merged[svid] = sat
        self.data[talker] = merged

