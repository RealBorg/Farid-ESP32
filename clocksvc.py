"""Stateless IPv4 NTP: GPS-backed fresh samples only, timestamps in microseconds."""
import time
import struct
from timebase import iso_ns, US, NS, PRECISION, at_snapshot, fresh_snapshot
NTP_DELTA = {1970:2208988800,2000:3155673600}[time.gmtime(0)[0]]

def dispersion_fixed(ns):
    return min(0xffffffff,(max(0,ns)*65536+NS-1)//NS)

def dispersion_ns(state, tick):
    if not fresh_snapshot(state,tick): return 16*NS
    # RFC 5905 nominal 15 ppm growth since the reference observation.
    age_us = max(0,tick-state[3])
    rate_ppb = max(15000, 3*state[8]) if len(state)>8 else 15000
    return state[6]*1000 + (age_us*rate_ppb+999999)//1000000


def snapshot_precision(state):
    return state[7] if len(state)>7 else PRECISION


def ntp_quality(gps):
    state=gps.clock.state
    tick=gps.pps.poll()
    ok=fresh_snapshot(state,tick)
    label='WAIT' if state[0] is None else 'HOLDOVER' if tick-state[3]>2*US else state[4]
    return (0 if ok else 3, 1 if ok else 16, snapshot_precision(state), dispersion_ns(state,tick),
            b'PPS\0' if ok and label=='PPS' else b'GPS ' if ok else b'INIT',
            None if state[5] is None else state[5]*1000, label)

def now_ns(gps):
    return gps.now_ns()

def ntp_stamp_us(us):
    sec, frac = divmod(us,US)
    return struct.pack('!II',(sec+NTP_DELTA)&0xffffffff,(frac<<32)//US)

def daytime(ns):
    return b'UTC unavailable\r\n' if ns is None else (iso_ns(ns)+'\r\n').encode()

def time_packet(ns):
    return None if ns is None else struct.pack('!I',(ns//NS+NTP_DELTA)&0xffffffff)

def ntp_prefix_snapshot(request, received_us, state, tick):
    if len(request)<48 or request[0]&7!=3 or received_us is None: return None
    version=(request[0]>>3)&7
    if version not in (3,4) or not fresh_snapshot(state,tick): return None
    refid=b'PPS\0' if state[4]=='PPS' else b'GPS '
    prefix=struct.pack('!BBbbII4s',(version<<3)|4,1,4,snapshot_precision(state),0,dispersion_fixed(dispersion_ns(state,tick)),refid)
    return prefix+ntp_stamp_us(state[5])+request[40:48]+ntp_stamp_us(received_us)

def ntp_prefix(request, received_us, gps):
    state=gps.clock.state
    return ntp_prefix_snapshot(request,received_us,state,gps.pps.poll())

def ntp_reply(request, received_us, gps, transmit_us=None):
    state=gps.clock.state
    tick=gps.pps.poll()
    result=ntp_prefix_snapshot(request,received_us,state,tick)
    if result is None: return None
    return result+ntp_stamp_us(at_snapshot(state,gps.pps.poll()) if transmit_us is None else transmit_us)
