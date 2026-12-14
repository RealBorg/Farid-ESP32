"""GPS-only virtual UTC, integer microseconds on the shared monotonic PPS timer.
Calendar conversions use the port epoch, never the RTC. No persistent clock state.
"""
import time
import math
NS = 1000000000
US = 1000000


def iso_ns(ns):
    if ns is None: return None
    sec, frac = divmod(ns, NS)
    return '%04d-%02d-%02dT%02d:%02d:%02d.%06dZ' % (time.gmtime(sec)[:6]+(frac//1000,))


def smoothing_factor(value):
    if type(value) is not int or not 1 <= value <= 1000:
        raise ValueError('SMOOTHING must be 1..1000')
    return value


def trunc_div(n, d):
    return n//d if n >= 0 else -((-n)//d)


# Immutable tuple layout; one writer (GNSS), any number of readers.
# anchor UTC, anchor monotonic, rate ppb, last sample, source, reference UTC,
# estimated reference uncertainty in us. Publish the entire tuple atomically.
EMPTY = (None, 0, 0, None, 'WAIT', None, 16000000)
PRECISION = -15
PRECISION_US = 31  # ceil(2**-15 seconds in microseconds)
PPS_FLOOR_US = 1000  # deferred GPIO callback, not hardware edge capture
NMEA_FLOOR_US = 5000  # calibrated serial arrival still has scheduling error
NMEA_WARMUP_US = 50000  # only a few PPS latency observations so far
NMEA_UNCALIBRATED_US = 250000  # unknown receiver scheduling delay


class Jitter:
    """Exponentially weighted RMS innovation, bounded state and integer samples."""
    def __init__(self):
        self.variance = 0
        self.samples = 0

    @property
    def us(self):
        return int(math.ceil(math.sqrt(self.variance))) if self.samples else None

    def observe(self, error):
        square = min(abs(error), 1000000)**2
        self.variance = square if not self.samples else (7*self.variance+square+7)//8
        self.samples += 1


def at_snapshot(state, tick):
    anchor, base, rate = state[0], state[1], state[2]
    if anchor is None: return None
    delta = tick-base
    return anchor + delta + trunc_div(delta*rate, 1000000000)

def fresh_snapshot(state, tick):
    sample = state[3]
    return (state[4] in ('NMEA SAT','GNSS 2D','GNSS 3D','PPS') and
            sample is not None and 0 <= tick-sample <= 2*US)

class Clock:
    def __init__(self, mono, smoothing=6):
        self.mono = mono
        self.smoothing = smoothing_factor(smoothing)
        self.state = EMPTY
        self.frequency_interval_us = 0
        self.accumulated_correction_us = 0
        self.phase_correction_us = 0
        self.rate_correction_us = 0
        self.phase_residual_us = None
        self.raw_offset_us = None
        self.revision = 0
        self.pps_jitter = Jitter()
        self.nmea_jitter = Jitter()
        self._source_sample = {}

    @property
    def anchor_us(self): return self.state[0]
    @property
    def anchor_tick(self): return self.state[1]
    @property
    def frequency_ppb(self): return self.state[2]
    @property
    def last_sample_us(self): return self.state[3]
    @property
    def last_label(self): return self.state[4]
    @property
    def reference_us(self): return self.state[5]
    @property
    def offset_us(self):
        s = self.state
        return None if s[0] is None else s[0]-s[1]

    def at(self, tick): return at_snapshot(self.state, tick)
    def now_us(self):
        state = self.state
        return at_snapshot(state, self.mono.poll())
    def now_ns(self):
        us = self.now_us()
        return None if us is None else us*1000
    def fresh(self, tick): return fresh_snapshot(self.state, tick)

    @property
    def uncertainty_us(self): return self.state[6]

    def update(self, utc_us, tick, label, uncertainty_us=None):
        # Only the GNSS owner writes. Initial alignment and forced phase steps
        # are not oscillator corrections. Include already applied rate drift
        # as well as incremental smoothing, otherwise feedback underestimates
        # the required oscillator correction.
        old = self.state
        anchor, base, rate, sample, previous_label, _ = old[:6]
        if sample is not None and tick <= sample: return False
        prior = at_snapshot(old, tick)
        error = None if prior is None else utc_us-prior
        self.raw_offset_us = utc_us-tick
        self.phase_residual_us = error
        source = 'PPS' if label == 'PPS' else 'NMEA'
        jitter = self.pps_jitter if source == 'PPS' else self.nmea_jitter
        last = self._source_sample.get(source)
        # Compare successive observations of the same source, not a phase
        # step between PPS and serial or a long interval across an outage.
        if last is not None and 0 < tick-last[1] <= 2500000:
            elapsed = tick-last[1]
            innovation = utc_us-last[0]-elapsed-trunc_div(elapsed*rate,NS)
            jitter.observe(innovation)
        self._source_sample[source] = (utc_us,tick)
        if uncertainty_us is None:
            uncertainty_us = PPS_FLOOR_US if source == 'PPS' else NMEA_UNCALIBRATED_US
        reset = (prior is None or abs(error)>250000 or
                 (label == 'PPS') != (previous_label == 'PPS') or
                 (previous_label == 'NMEA' and label != 'NMEA') or
                 (sample is not None and tick-sample>2500000))
        phase = 0 if reset else trunc_div(error,self.smoothing)
        if prior is not None:
            self.rate_correction_us += prior-anchor-(tick-base)
            # Unqualified NMEA is not evidence for a new frequency estimate.
            if label != 'NMEA': self.phase_correction_us += phase
        self.accumulated_correction_us = self.rate_correction_us+self.phase_correction_us
        self.frequency_interval_us = tick  # uptime from monotonic initialization
        # Avoid noisy startup estimates; update on qualified non-step samples.
        if tick >= 60*US and not reset and label != 'NMEA':
            rate = max(-500000,min(500000,trunc_div(self.accumulated_correction_us*1000000000,tick)))
        new_anchor = utc_us if reset else prior+phase
        if reset and (error is None or abs(error)>250000): self.revision += 1
        # Include source uncertainty, a conservative three-RMS jitter term,
        # and residual phase still present after the filtered correction.
        floor = max(PRECISION_US, uncertainty_us)
        residual = abs(utc_us-new_anchor)
        uncertainty = floor + 3*(jitter.us or 0) + residual
        self.state = (new_anchor,tick,rate,tick,label,new_anchor,uncertainty)
        return True
