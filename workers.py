"""Independent FreeRTOS-backed MicroPython workers. No UI or client I/O here."""
import _thread
import socket
import sys
import select
from time import ticks_us, ticks_diff, sleep_ms
from net import Readiness, would_block
from clocksvc import ntp_prefix_snapshot, ntp_stamp_us
from timebase import at_snapshot

ERROR = select.POLLERR | select.POLLHUP | getattr(select, 'POLLNVAL', 0)

class Mailbox:
    """Bounded synchronized queue; swap batches under lock."""
    def __init__(self, capacity):
        self.lock = _thread.allocate_lock()
        self.items = []
        self.capacity = capacity
        self.dropped = 0

    def put(self, value):
        with self.lock:
            if len(self.items) >= self.capacity:
                self.dropped += 1
                return False
            self.items.append(value)
            return True

    def take(self):
        # An empty observation may defer a concurrent arrival by one main
        # iteration, but cannot lose it. Avoid waking a worker on idle drains.
        if not self.items: return ()
        with self.lock:
            items = self.items
            self.items = []
            return items

class Worker:
    def __init__(self, name, job, stats=None):
        self.name, self.job = name, job
        self.running = False
        self.done = _thread.allocate_lock()
        self.error = None
        self.stats = {} if stats is None else stats
        self.published = ()
        self.last_publish = ticks_us()
        self.publish()

    def start(self):
        self.done.acquire()
        self.running = True
        try:
            # Larger than the ESP32 default to cover nested parser/lock calls.
            if sys.implementation.name == 'micropython':
                previous = _thread.stack_size(16384)
                try: _thread.start_new_thread(self.entry, ())
                finally: _thread.stack_size(previous)
            else:
                _thread.start_new_thread(self.entry, ())
        except BaseException:
            self.running = False
            self.done.release()
            raise

    def entry(self):
        try:
            self.job(self)
        except Exception as e:
            self.error = str(e)
        finally:
            try: self.publish()
            finally:
                self.running = False
                self.done.release()

    def stop(self):
        self.running = False
        # All worker poll waits are bounded. Do not close a live worker's I/O.
        start = ticks_us()
        while not self.done.acquire(False):
            if ticks_diff(ticks_us(), start) > 2000000:
                raise RuntimeError(self.name + ' worker did not stop; reset required')
            sleep_ms(5)
        self.done.release()

    def measure(self, key, start):
        self.record(key, ticks_diff(ticks_us(), start))

    def record(self, key, elapsed):
        # Private mutable counters; only the worker writes them.
        row = self.stats.get(key)
        if row is None:
            row = self.stats[key] = {'count':0, 'time':0, 'max':0,
                                   'over_5ms':0, 'over_10ms':0, 'over_20ms':0, 'over_50ms':0}
        row['count'] += 1
        row['time'] += elapsed
        if elapsed > row['max']: row['max'] = elapsed
        if elapsed > 5000: row['over_5ms'] += 1
        if elapsed > 10000: row['over_10ms'] += 1
        if elapsed > 20000: row['over_20ms'] += 1
        if elapsed > 50000: row['over_50ms'] += 1

    def publish(self):
        self.published = tuple((k,tuple(v.items())) for k,v in self.stats.items())
        self.last_publish = ticks_us()

    def maybe_publish(self):
        if ticks_diff(ticks_us(),self.last_publish)>=250000: self.publish()

    def snapshot(self):
        result = {k:dict(row) for k,row in self.published}
        for v in result.values(): v['avg']=v['time']/v['count'] if v['count'] else 0
        return result


def gnss_loop(worker, app):
    uart = app.uart
    ready = Readiness()
    ready.register(uart)
    last_maintenance = ticks_us()
    while worker.running:
        start = ticks_us()
        events = ready.events(20, stable=True)
        wait_elapsed = ticks_diff(ticks_us(), start)
        if not worker.running: break
        for _, flags in events:
            if flags & ERROR: raise OSError('GNSS UART poll error %s' % flags)
            if flags & select.POLLIN:
                start = ticks_us()
                app.read_gps()
                worker.measure('gps', start)
        worker.record('gps_wait', wait_elapsed)
        worker.maybe_publish()
        if ticks_diff(ticks_us(), last_maintenance) >= 1000000:
            last_maintenance = ticks_us()
            app.gps.uptime()


def ntp_loop(worker, sock, gps):
    ready = Readiness()
    ready.register(sock)
    while worker.running:
        start = ticks_us()
        events = ready.events(20, stable=True)
        ready_tick = ticks_us()
        wait_elapsed = ticks_diff(ready_tick, start)
        if not worker.running: break
        for _, flags in events:
            if flags & ERROR: raise OSError('NTP UDP poll error %s' % flags)
            if not flags & select.POLLIN: continue
            start = ticks_us()
            try:
                data, addr = sock.recvfrom(512)
                received_tick = ticks_us()
                # One immutable mapping for T2 and T3; no clock/GNSS lock.
                state = gps.clock.state
                rx_mono = gps.pps.receipt_us(received_tick)
                received = at_snapshot(state,rx_mono)
                prefix = ntp_prefix_snapshot(data,received,state,rx_mono)
                if prefix is not None:
                    tx_mono = rx_mono + ticks_diff(ticks_us(),received_tick)
                    sock.sendto(prefix+ntp_stamp_us(at_snapshot(state,tx_mono)),addr)
                    worker.measure('ntp_rx_to_send', received_tick)
                worker.record('ntp_dispatch', ticks_diff(received_tick, ready_tick))
            except OSError as e:
                if not would_block(e):
                    # Wi-Fi disconnection/routing failures are transient.
                    sleep_ms(1)
            finally:
                worker.measure('ntp', start)
        worker.record('ntp_wait', wait_elapsed)
        worker.maybe_publish()


def ntp_socket():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(('0.0.0.0', 123))
        sock.setblocking(False)
        return sock
    except BaseException:
        sock.close()
        raise
