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


def trunc_div(n, d):
    return n//d if n >= 0 else -((-n)//d)


# Immutable tuple layout; one writer (GNSS), any number of readers.
# anchor UTC, anchor monotonic, rate ppb, last sample, source, reference UTC,
# estimated reference uncertainty in us, NTP precision exponent, frequency sigma ppb.
# Publish the entire tuple atomically.
PRECISION = -15  # fallback when the boot benchmark is unavailable
PRECISION_US = 31
# Independent scalar filters, in us (phase/latency) and ppm (frequency).
# These are initial tuning parameters, not hardware accuracy specifications.
# The physical oscillator is shared by PPS and NMEA; observation noise
# is source-specific, not the clock's process noise.
PHASE_PROCESS_US = 1000.0/6.0  # us / sqrt(second), previous default
PPS_INITIAL_SIGMA_US = 2000.0
NMEA_INITIAL_SIGMA_US = 5000.0
FREQUENCY_PROCESS_PPM2 = 0.0004  # ppm^2 / second
FREQUENCY_WINDOW_US = 60*US
FREQUENCY_INITIAL_SIGMA_PPM = 50.0
LATENCY_PROCESS_US2 = 25.0  # us^2 / second; calibration ages without PPS
LATENCY_INITIAL_SIGMA_US = 8000.0  # observation/first PPS calibration prior
# NMEA without an independent second-boundary reference has an unknown
# constant receiver/host delay. This prior cannot shrink from NMEA alone.
# 3 sigma = approximately 250 ms, until the first PPS latency observation.
LATENCY_UNCALIBRATED_SIGMA_US = 250000.0/3.0
EMPTY = (None, 0, 0, None, 'WAIT', None, 16000000, PRECISION, 50000)


def precision_us(exponent):
    if exponent >= 0:
        return US << exponent
    scale = 1 << -exponent
    return max(1, (US+scale-1)//scale)


class ScalarKalman:
    """Random-walk scalar estimate; variance and process noise in state units."""
    def __init__(self, value=0.0, variance=1.0, process=0.0):
        self.value = float(value)
        self.variance = float(variance)
        self.process = float(process)
        self.gain = 0.0
        self.innovation = None
        self.updates = 0

    def predicted_variance(self, dt):
        return self.variance + self.process*max(0.0, dt)

    def predict(self, dt, extra_variance=0.0):
        self.variance = self.predicted_variance(dt)+max(0.0, extra_variance)

    def reset(self, value, variance):
        self.value = float(value)
        self.variance = max(1e-12, float(variance))
        self.gain = 0.0
        self.innovation = None

    def update(self, observation, measurement_variance):
        r = max(1e-12, float(measurement_variance))
        s = self.variance+r
        self.gain = self.variance/s
        self.innovation = observation-self.value
        self.value += self.gain*self.innovation
        # Algebraically equivalent to (1-K)*P, without cancellation.
        self.variance = max(1e-12, self.variance*r/s)
        self.updates += 1
        return self.value

    @property
    def sigma(self):
        return math.sqrt(self.variance)

    def diagnostics(self):
        return dict(estimate=self.value, sigma=self.sigma, variance=self.variance,
                    gain=self.gain, innovation=self.innovation, updates=self.updates)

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

    def measurement_sigma(self, initial_sigma, precision, difference_factor=1.0):
        # Exponentially retire the initial observation-noise prior as real
        # measurements arrive; no fixed warm-up penalty or abrupt threshold.
        # The measured timer precision is the sole lower bound.
        weight = (7.0/8.0)**min(self.samples,128)
        variance = weight*initial_sigma**2
        if self.samples:
            variance += (1.0-weight)*self.variance*difference_factor
        return max(float(precision), math.sqrt(variance))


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
    def __init__(self, mono, precision=PRECISION):
        self.mono = mono
        self.precision = int(precision)
        self.precision_us = precision_us(self.precision)
        self.state = EMPTY[:7]+(self.precision, EMPTY[8])
        self.phase_filter = ScalarKalman(process=PHASE_PROCESS_US**2)
        self.frequency_filter = ScalarKalman(variance=FREQUENCY_INITIAL_SIGMA_PPM**2,
                                             process=FREQUENCY_PROCESS_PPM2)
        self._frequency_window = None
        self.frequency_rejected = 0
        self.phase_resets = 0
        self.phase_source_switches = 0
        self._phase_sources = {
            'PPS': {'updates': 0, 'gain': None, 'measurement_sigma_us': None,
                    'innovation_us': None, 'correction_us': None},
            'NMEA': {'updates': 0, 'gain': None, 'measurement_sigma_us': None,
                     'innovation_us': None, 'correction_us': None},
        }
        self.measurement_sigma_us = None
        self.systematic_uncertainty_us = None
        self.posterior_phase_sigma_us = None
        self.filter_diagnostics = {}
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

    def _frequency_observation(self, tick, source, sigma, reset, qualified):
        # Use non-overlapping same-source baselines. Differencing absolute
        # offsets as integers avoids floating-point loss at Unix-epoch scale.
        if reset or not qualified:
            self._frequency_window = None
        if not qualified:
            return
        window = self._frequency_window
        if window is None or window[2] != source:
            self._frequency_window = (tick, self.raw_offset_us, source, sigma)
            return
        elapsed = tick-window[0]
        if elapsed < FREQUENCY_WINDOW_US:
            return
        self._frequency_window = None
        dt = elapsed/US
        observed_ppm = (self.raw_offset_us-window[1])/dt
        # Endpoint noise, not the fixed source bias (which cancels).
        r = max(0.05**2, (window[3]**2+sigma**2)/(dt*dt))
        if abs(observed_ppm) > 500:
            self.frequency_rejected += 1
            return
        self.frequency_filter.update(observed_ppm, r)
        self.frequency_interval_us = elapsed

    def update(self, utc_us, tick, label, uncertainty_us=None):
        # One writer. All filter math is relative; UTC and monotonic anchors
        # remain integer microseconds, and NTP consumes only the snapshot.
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
        if last is not None and 0 < tick-last[1] <= 2500000:
            elapsed = tick-last[1]
            innovation = utc_us-last[0]-elapsed-trunc_div(elapsed*rate,NS)
            jitter.observe(innovation)
        self._source_sample[source] = (utc_us,tick)
        if uncertainty_us is None:
            uncertainty_us = (0 if source == 'PPS' else
                              int(math.ceil(3*LATENCY_UNCALIBRATED_SIGMA_US)))
        # Successive differences contain two observations' noise. Keep the
        # initial noise prior separate from absolute reference uncertainty.
        default_sigma = PPS_INITIAL_SIGMA_US if source == 'PPS' else NMEA_INITIAL_SIGMA_US
        sigma = jitter.measurement_sigma(default_sigma,self.precision_us,0.5)
        self.measurement_sigma_us = sigma
        previous_systematic = self.systematic_uncertainty_us
        self.systematic_uncertainty_us = max(0, uncertainty_us)
        dt = 0.0 if sample is None else (tick-sample)/US
        self.frequency_filter.predict(dt)
        # Both references update the same phase state. On a reference
        # transition, allow the new reference to correct a prior source bias.
        switched = (prior is not None and
                    ((label == 'PPS') != (previous_label == 'PPS') or
                     (label == 'NMEA') != (previous_label == 'NMEA')))
        if switched:
            self.phase_source_switches += 1
        reset_reason = ('initial' if prior is None else
                        'discontinuity' if abs(error)>250000 else None)
        reset = reset_reason is not None
        gap = sample is not None and tick-sample>2500000
        self._frequency_observation(tick, source, sigma, reset or switched or gap,
                                    label!='NMEA')
        new_rate = max(-500000,min(500000,int(round(self.frequency_filter.value*1000))))
        if reset:
            self.phase_filter.reset(0, sigma*sigma)
            self.phase_resets += 1
            phase = 0
            new_anchor = utc_us
        else:
            # Scalar approximation: propagate frequency uncertainty over the
            # sample interval, without a phase/frequency cross covariance.
            extra = self.frequency_filter.variance*dt*dt
            if switched:
                extra += ((previous_systematic or 0)/3.0)**2
            self.phase_filter.predict(dt, extra)
            correction = self.phase_filter.update(error, sigma*sigma)
            phase = int(round(correction))
            new_anchor = prior+phase
            self.phase_filter.value -= phase  # rebase fractional phase
        # Replace the diagnostic row rather than mutating published data.
        previous = self._phase_sources[source]
        self._phase_sources[source] = {
            'updates': previous['updates'] + (0 if reset else 1),
            'gain': None if reset else self.phase_filter.gain,
            'measurement_sigma_us': sigma,
            'innovation_us': None if reset else self.phase_filter.innovation,
            'correction_us': None if reset else phase,
            'posterior_sigma_us': self.phase_filter.sigma,
            'last_sample_us': tick,
        }
        if prior is not None:
            self.rate_correction_us += prior-anchor-(tick-base)
            if label != 'NMEA': self.phase_correction_us += phase
        self.accumulated_correction_us = self.rate_correction_us+self.phase_correction_us
        if reset and (error is None or abs(error)>250000): self.revision += 1
        self.posterior_phase_sigma_us = self.phase_filter.sigma
        # Root dispersion estimates uncertainty of the filtered clock, not
        # RMS of raw observations. Systematic source errors are not averaged.
        uncertainty = max(self.precision_us, int(math.ceil(
            self.systematic_uncertainty_us+3*self.posterior_phase_sigma_us)))
        freq_sigma_ppb = int(math.ceil(self.frequency_filter.sigma*1000))
        self.state = (new_anchor,tick,new_rate,tick,label,new_anchor,uncertainty,
                      self.precision,freq_sigma_ppb)
        self.filter_diagnostics = {
            'phase': self.phase_filter.diagnostics(),
            'phase_source': source,
            'phase_sources': dict(self._phase_sources),
            'phase_process_us2_per_second': self.phase_filter.process,
            'phase_source_switches': self.phase_source_switches,
            'phase_reset_reason': reset_reason,
            'frequency': self.frequency_filter.diagnostics(),
            'phase_sigma_us': self.posterior_phase_sigma_us,
            'measurement_sigma_us': sigma,
            'systematic_uncertainty_us': self.systematic_uncertainty_us,
            'phase_uncertainty_3sigma_us': 3*self.posterior_phase_sigma_us,
            'precision_bound_us': self.precision_us,
            'dispersion_at_reference_us': uncertainty,
            'frequency_sigma_ppb': freq_sigma_ppb,
            'frequency_window_seconds': self.frequency_interval_us/US,
            'frequency_pending_seconds': None if self._frequency_window is None else
                (tick-self._frequency_window[0])/US,
            'frequency_rejected': self.frequency_rejected,
            'phase_resets': self.phase_resets,
            'filtered_residual_us': utc_us-new_anchor,
        }
        return True
