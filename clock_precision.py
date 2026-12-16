"""Boot-only measurement of the timer used by the virtual UTC clock.

No RTC or wall-clock time is used. Inter-read spacing includes Python loop
overhead; the separately timed call loop gives an approximate net call cost.
A p95 spacing is a conservative operational precision estimate, not UTC
accuracy or a guarantee about interrupt latency after Wi-Fi is enabled.
"""
from timebase import PRECISION

FREQUENCIES_MHZ = (80,160,240)


def ntp_exponent(ns):
    """Smallest signed power of two seconds not less than ns."""
    ns = max(1, int(ns))
    if ns >= 1000000000:
        p = 0
        while p < 30 and ns > (1000000000 << p):
            p += 1
        return p
    p = 0
    while p > -30 and (ns << (1-p)) <= 1000000000:
        p -= 1
    return p


def measure(read, delta, scale_ns, timer, samples):
    # Allocate before timing. Each successive read includes the loop,
    # delta calculation and list assignment; do not call it pure timer cost.
    values = [0]*samples
    prev = read()
    for i in range(samples):
        current = read()
        values[i] = delta(current,prev)*scale_ns
        prev = current
    values = sorted(v for v in values if v >= 0)
    positive = [v for v in values if v > 0]
    start = timer.ticks_us()
    for _ in range(samples):
        read()
    call_elapsed = timer.ticks_diff(timer.ticks_us(),start)
    start = timer.ticks_us()
    for _ in range(samples):
        pass
    baseline = timer.ticks_diff(timer.ticks_us(),start)
    p95 = values[(95*len(values)+99)//100-1] if values else None
    resolution = positive[0] if positive else None
    call_ns = max(0,(call_elapsed-baseline)*1000//samples)
    precision = None if resolution is None else max(resolution,p95,call_ns)
    return dict(samples=samples, valid_samples=len(values),
                zero_deltas=len(values)-len(positive),
                min_positive_delta_ns=resolution,
                p50_delta_ns=values[len(values)//2] if values else None,
                p95_delta_ns=p95, max_delta_ns=values[-1] if values else None,
                mean_call_loop_ns=max(0,call_elapsed*1000//samples),
                mean_empty_loop_ns=max(0,baseline*1000//samples),
                estimated_call_ns=call_ns,
                estimated_precision_ns=precision,
                ntp_precision=None if precision is None else ntp_exponent(precision))


def benchmark(machine=None, timer=None, samples=512):
    """Measure 80/160/240 MHz before workers; restore original frequency."""
    if machine is None:
        import machine
    if timer is None:
        import time as timer
    import gc
    if samples < 2:
        raise ValueError('at least two clock samples required')
    result = dict(timer='ticks_us', frequencies={}, ntp_precision=PRECISION,
                  original_hz=None, restored_hz=None, restore_error=None)
    try:
        original = machine.freq()
        result['original_hz'] = original
    except (AttributeError, OSError, TypeError, ValueError) as e:
        result['error'] = str(e)
        return result
    exponents = []
    try:
        for mhz in FREQUENCIES_MHZ:
            row = {}
            result['frequencies'][str(mhz)] = row
            try:
                machine.freq(mhz*1000000)
                row['actual_hz'] = machine.freq()
                if row['actual_hz'] != mhz*1000000:
                    row['error'] = 'requested frequency not selected'
                    continue
                gc.collect()
                row['ticks_us'] = measure(timer.ticks_us,timer.ticks_diff,1000,timer,samples)
                p = row['ticks_us']['ntp_precision']
                if p is not None:
                    exponents.append(p)
                # ticks_ns is not a standard MicroPython API. If the port
                # provides it, measure it too, but do not use wall time or
                # substitute it for the actual ticks_us-based NTP clock.
                read_ns = getattr(timer,'ticks_ns',None)
                if read_ns is not None:
                    try:
                        row['ticks_ns'] = measure(read_ns,lambda a,b:a-b,1,timer,samples)
                    except (AttributeError,OSError,TypeError,ValueError) as e:
                        row['ticks_ns_error'] = str(e)
                else:
                    row['ticks_ns'] = None
            except (AttributeError,OSError,TypeError,ValueError) as e:
                row['error'] = str(e)
    finally:
        try:
            machine.freq(original)
            result['restored_hz'] = machine.freq()
            if result['restored_hz'] != original:
                result['restore_error'] = 'original frequency not restored'
        except (AttributeError,OSError,TypeError,ValueError) as e:
            result['restore_error'] = str(e)
    # Runtime CPU frequency may change; one conservative exponent works
    # across all successfully measured speeds without touching the NTP path.
    if exponents:
        result['ntp_precision'] = max(exponents)
    result['measured'] = bool(exponents)
    return result
