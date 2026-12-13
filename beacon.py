"""Prefix-free authenticated Base64 envelopes, RFC 5297 AES-SIV.
All printable ASCII messages use the same authenticated domain.
"""
import binascii
from hashlib import sha256
import time
from scheduler import stamp, OFFSET, valid
NS = 1000000000
from store import position_ok
from siv import SIV

SALT = b'FRD2 beacon HKDF-SHA256'
AD_TEXT = (b'FRD2 text',)


def hmac256(key, data):
    if len(key) > 64:
        key = sha256(key).digest()
    key = key + b'\0' * (64-len(key))
    inner = bytes(x ^ 0x36 for x in key)
    outer = bytes(x ^ 0x5c for x in key)
    return sha256(outer + sha256(inner + data).digest()).digest()


def key_material(psk):
    if isinstance(psk, str):
        psk = psk.encode('utf-8')
    if not isinstance(psk, bytes) or not psk:
        raise ValueError('PSK must be a nonempty string or bytes')
    prk = hmac256(SALT, psk)
    info = b'FRD2 AES-SIV'
    t1 = hmac256(prk, info+b'\x01')
    return t1 + hmac256(prk, t1+info+b'\x02')


def b64(data):
    return binascii.b2a_base64(data).rstrip(b'\r\n')


def printable(data):
    return bool(data) and all(32 <= x <= 126 for x in data)


def timestamp_text(unix_ns):
    sec, fraction = divmod(unix_ns, NS)
    if not valid(sec):
        raise ValueError('invalid UTC timestamp')
    return '%s.%06dZ' % (stamp(sec), fraction//1000)


def parse_time(message):
    """Strict UTC ISO prefix; return port-epoch nanoseconds, or raise ValueError."""
    if not printable(message):
        raise ValueError('invalid message')
    token = message.split(b' ', 1)[0].decode('ascii')
    if len(token) != 27 or token[4]!='-' or token[7]!='-' or token[10]!='T' or token[13]!=':' or token[16]!=':' or token[19]!='.' or token[26]!='Z':
        raise ValueError('invalid UTC syntax')
    fields = (token[:4], token[5:7], token[8:10], token[11:13], token[14:16], token[17:19])
    if not all(x.isdigit() for x in fields) or not token[20:26].isdigit():
        raise ValueError('invalid UTC digits')
    y,m,d,h,mi,s = parts = tuple(int(x) for x in fields)
    if not (2020<=y<2100 and 1<=m<=12 and 1<=d<=31 and h<24 and mi<60 and s<60):
        raise ValueError('invalid UTC date/time')
    epoch = time.mktime(parts+(0,0))
    if time.gmtime(epoch)[:6] != parts or not valid(epoch+OFFSET):
        raise ValueError('invalid UTC date')
    return int(epoch)*NS + int(token[20:26])*1000


def position_message(row, station=None, unix_ns=None):
    if not position_ok(row):
        raise ValueError('invalid position')
    if unix_ns is None:
        unix_ns = row['time']*NS
    return ('%s %.6f%s %.6f%s %.0fM' % (
        timestamp_text(unix_ns),
        abs(row['lat']), 'N' if row['lat']>=0 else 'S',
        abs(row['lng']), 'E' if row['lng']>=0 else 'W', row['alt'])).encode('ascii')


class Envelope:
    def __init__(self, psk, factory=SIV):
        self.siv = factory(key_material(psk))
        # Backend check; never silently send plaintext on crypto failure.
        probe = self.siv.seal(b'FRD', AD_TEXT)
        if self.siv.open(probe, AD_TEXT)!=b'FRD':
            raise ValueError('AES-SIV backend unavailable')

    def seal(self, message):
        if not printable(message):
            raise ValueError('printable ASCII required')
        return b64(self.siv.seal(message, AD_TEXT))

    def open(self, packet):
        if not 24<=len(packet)<=252 or len(packet)%4:
            raise ValueError('not an envelope')
        if not all(x in b'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/=' for x in packet):
            raise ValueError('not base64')
        raw = binascii.a2b_base64(packet)
        if b64(raw)!=packet or len(raw)<17:
            raise ValueError('invalid base64')
        text = self.siv.open(raw, AD_TEXT)
        if not printable(text):
            raise ValueError('invalid plaintext')
        return text


class Beacon:
    def __init__(self, interval, psk, station, envelope_factory=Envelope):
        self.station = station
        self.interval = 0
        self.envelope = None
        self.encrypted = psk not in ('', b'', None)
        self.error = None
        self.next_attempt = 0
        self.last_sent = None
        self.attempt_text = None
        self.status = 'OFF'
        try:
            if isinstance(interval, bool) or not isinstance(interval,int) or interval < 0:
                raise ValueError('interval must be nonnegative integer seconds')
            self.interval = interval
            if self.encrypted:
                self.envelope = envelope_factory(psk)
        except Exception:
            # Never silently downgrade encryption or transmit on invalid config.
            self.error = 'invalid config/crypto'
            self.status = 'ERROR'
        if not self.error and self.interval:
            self.status = 'WAIT FIX'

    def receive(self, message):
        if not self.envelope:
            return message, 'plain'
        try:
            return self.envelope.open(message), 'authenticated'
        except Exception:
            return message, 'plain'

    def transmit(self, uptime, now, row, live, send, unix_ns=None):
        """One attempt, shared by automatic and manual beacon paths."""
        self.attempt_text = None
        if self.error:
            self.status = 'ERROR'
        elif not live or not row or not position_ok(row) or not 0 <= now-row['time'] <= 5:
            self.status = 'WAIT FIX'
        else:
            try:
                msg = position_message(row, self.station, unix_ns)
                self.attempt_text = msg
                if self.encrypted:
                    msg = self.envelope.seal(msg)
                result = send(msg)
            except Exception:
                self.status = 'ERROR'
            else:
                if result is None:
                    self.last_sent = uptime
                    self.next_attempt = uptime+self.interval*1000
                    self.status = 'TX STARTED'
                else:
                    self.status = result
        return self.status

    def poll(self, uptime, now, row, live, send, unix_ns=None):
        if self.error or not self.interval or uptime < self.next_attempt:
            return
        self.next_attempt = uptime+1000  # bounded retries while waiting for fix/radio
        self.transmit(uptime, now, row, live, send, unix_ns)

    def info(self):
        return 'BEACON: %ss %s %s' % (self.interval, 'PSK' if self.encrypted else 'PLAIN', self.status)
