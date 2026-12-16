"""Bounded startup negotiation for L76K/CASIC NMEA UARTs.

The receiver can retain its speed across an MCU reset. Never issue PCAS01
until the current baud has been verified, and verify again after changing it.
No input observed during negotiation is passed to the UTC discipline.
"""
from gnss import command, checksum_ok

BAUDS = (4800, 9600, 19200, 38400, 57600, 115200)
FACTORY_BAUD = 9600


def valid_nmea(raw):
    try:
        # Only standard GNSS talker sentences, not command echoes/ACKs.
        line = raw.rstrip(b'\r').decode('ascii')
        return (len(line) <= 250 and line.startswith('$G') and
                len(line) > 7 and line[6] == ',' and checksum_ok(line))
    except (UnicodeError, ValueError):
        return False


def probe(uart, timer, timeout_ms=3000, required=2):
    """Require consecutive complete checksummed sentences at this speed."""
    start = timer.ticks_ms()
    buf = b''
    count = 0
    while timer.ticks_diff(timer.ticks_ms(), start) < timeout_ms:
        data = uart.read(512)
        if data:
            buf += data
            while b'\n' in buf:
                raw, buf = buf.split(b'\n',1)
                if valid_nmea(raw):
                    count += 1
                    if count >= required:
                        return True
                else:
                    count = 0
            if len(buf)>512:
                buf = b''
                count = 0
        else:
            timer.sleep_ms(10)
    return False


def negotiate(uart, set_baud, target, timer, previous=None, timeout_ms=3000):
    """Return actual UART setting and verification diagnostics.

    Try target, factory and previous speed (deduplicated). In case of a
    failed transition, re-detect instead of assuming the command succeeded.
    If no stream is found, leave the UART at factory baud for late startup.
    """
    if target not in BAUDS:
        raise ValueError('unsupported L76K target baud')
    result = dict(target_baud=target, detected_baud=None, baud=FACTORY_BAUD,
                  verified=False, change_attempted=False, changed=False,
                  attempts=[], state='no_nmea')

    def check(rate):
        set_baud(rate)
        # Discard bytes captured at the preceding baud; bounded even if
        # the receiver is continuously transmitting.
        uart.read(4096)
        ok = probe(uart,timer,timeout_ms)
        result['attempts'].append({'baud':rate,'verified':ok})
        result['baud'] = rate
        result['verified'] = ok
        return ok

    candidates = []
    for rate in (target, FACTORY_BAUD, previous):
        if rate in BAUDS and rate not in candidates:
            candidates.append(rate)
    detected = None
    for rate in candidates:
        if check(rate):
            detected = rate
            break
    result['detected_baud'] = detected
    if detected is None:
        set_baud(FACTORY_BAUD)
        result['baud'] = FACTORY_BAUD
        return result
    if detected == target:
        result['state'] = 'already_target'
        return result

    result['change_attempted'] = True
    payload = command('PCAS01,%d' % BAUDS.index(target))
    try:
        written = uart.write(payload)
    except OSError as e:
        written = None
        result['write_error'] = str(e)
    # UART.write may only queue bytes; give the complete command time to
    # leave the wire before reinitializing the peripheral.
    timer.sleep_ms((len(payload)*10000+detected-1)//detected+100)
    if written == len(payload) and check(target):
        result['changed'] = True
        result['state'] = 'switched'
        return result
    # The receiver may have accepted the command despite lost output.
    for rate in (target, detected):
        if check(rate):
            result['changed'] = rate != detected
            result['state'] = 'switched' if rate == target else 'fallback'
            return result
    set_baud(detected)
    result['baud'] = detected
    result['verified'] = False
    result['state'] = 'transition_unverified'
    return result
