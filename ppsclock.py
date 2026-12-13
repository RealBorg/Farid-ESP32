"""Extended monotonic ticks_us and deferred (soft) GPIO PPS capture.
Immutable tuples publish the timer reference, edge history and pairing state.
The NTP path only reads the timer reference; no PPS or GNSS lock is needed.
Soft callback time is not the physical edge time; verify absolute UTC.
"""
import time
import _thread

class PPSClock:
    def __init__(self, shift=0):
        self.lock = _thread.allocate_lock()
        self.base = (time.ticks_us(), 0)
        self.capture = 'OFF'
        self.shift = shift
        self.pin = None
        self.edges = (None, None)  # latest, preceding extended callback time
        self.pairing = (None, 0, None)  # candidate, consecutive pairs, last lock time
        self.delay = None

    def attach(self, pin):
        from machine import Pin
        self.close()
        # ESP32 Pin.irq uses deferred Python callbacks by default. Never
        # request hard=True (or access a hardware capture peripheral).
        self.pin = pin
        self.capture = 'SOFT'
        try:
            pin.irq(trigger=Pin.IRQ_RISING, handler=self.edge_irq)
        except Exception:
            self.close()
            raise

    def edge_irq(self, pin):
        tick = time.ticks_us()
        if self.capture != 'SOFT' or pin is not self.pin:
            return
        self.edges = (self.receipt_us(tick), self.edges[0])

    def poll(self):
        raw, elapsed = self.base
        delta = time.ticks_diff(time.ticks_us(), raw)
        if delta < 0: raise RuntimeError('monotonic timer sampling gap')
        if delta < 1000000:
            return elapsed + delta
        with self.lock:
            raw, elapsed = self.base
            now = time.ticks_us()
            delta = time.ticks_diff(now, raw)
            if delta < 0: raise RuntimeError('monotonic timer sampling gap')
            self.base = (now, elapsed + delta)
            return elapsed + delta

    def receipt_us(self, tick):
        raw, elapsed = self.base
        return elapsed + time.ticks_diff(tick, raw)

    def close(self):
        pin = self.pin
        self.capture = 'OFF'
        self.pin = None
        self.edges = (None, None)
        self.reset()
        self.delay = None
        if pin is not None:
            pin.irq(handler=None)

    def sample(self, receipt):
        """Associate GGA completion (extended us) with a preceding PPS."""
        edge, previous = self.edges
        now = self.poll()
        if edge is None or previous is None or not 0 <= now-receipt <= 2500000:
            return None
        period = edge-previous
        if receipt < edge:
            edge = previous  # GGA buffered across the next edge
        delay = receipt-edge
        if not 950000 <= period <= 1050000 or not 0 <= delay <= 950000:
            return None
        self.delay = delay
        return edge

    def pair(self, epoch, edge):
        if edge is None:
            self.reset()
            return False
        epoch += self.shift
        now = self.poll()
        if not 0 <= now-edge <= 2500000:
            self.reset()
            return False
        candidate, streak, last_pair = self.pairing
        if candidate is not None and epoch == candidate[0]:
            return False
        if (candidate is not None and epoch == candidate[0]+1
                and 950000 <= edge-candidate[1] <= 1050000):
            streak = min(3, streak+1)
        else:
            streak = 1
        self.pairing = ((epoch, edge), streak, now if streak >= 3 else None)
        return streak >= 3

    def reset(self):
        self.pairing = (None, 0, None)

    def fresh(self):
        now = self.poll()
        edge = self.edges[0]
        _, streak, last_pair = self.pairing
        return (self.capture == 'SOFT' and streak >= 3 and last_pair is not None
                and 0 <= now-last_pair <= 2500000 and edge is not None
                and 0 <= now-edge <= 1500000)

    def info(self):
        if self.capture == 'OFF':
            return ('PPS: OFF', 'NMEA timing; no GPIO IRQ')
        now = self.poll()
        edge, previous = self.edges
        period = None if edge is None or previous is None or not 0 <= now-edge <= 1500000 else edge-previous
        return ('PPS: SOFT %s' % ('LOCK' if self.fresh() else 'WAIT'),
                'Pulse: %s; GGA delay: %s; pairs: %d/3' % (
                    '--' if period is None else '%d us'%period,
                    '--' if self.delay is None else '%d ms'%(self.delay//1000), self.pairing[1]))
