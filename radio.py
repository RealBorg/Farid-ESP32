"""Small SX1262 raw-LoRa driver for V3 and V4.3; no external driver required.
Configurable Waveshare-compatible modulation; explicit header, CRC, normal IQ.
Uses polling, never waits for a complete TX packet inside the application loop.
"""
from machine import Pin, SPI
from time import sleep_ms, ticks_ms, ticks_diff, ticks_add
from rfparams import modulation, airtime_ms, calibration


class Radio:
    def __init__(self, frequency, power, fem=True, rx_frequency=None, sf=7, bw=0, cr=1):
        rx_frequency = frequency if rx_frequency is None else rx_frequency
        if not (850000000 <= frequency <= 930000000 and 850000000 <= rx_frequency <= 930000000):
            raise ValueError('driver HF tuning range is 850-930 MHz')
        params = modulation(sf, bw, cr)
        self.tx_frequency, self.rx_frequency = frequency, rx_frequency
        self.sf, self.bw, self.cr = sf, bw, cr
        self.fem = fem
        self.calibrated = self.frequency = None
        self.max_drive = 21 if fem else 22
        if type(power) is not int or not -9 <= power <= self.max_drive:
            raise ValueError('invalid drive')
        self.idle_hook = None
        self.default_power = power
        self.pa_mode = None
        self.tx_deadline = None
        self.tx_airtime = 0
        self.fem_enable = self.fem_tx = self.fem_power = None
        if fem:
            self.fem_enable = Pin(2, Pin.OUT, value=0)
            self.fem_tx = Pin(5, Pin.OUT, value=0)
            self.fem_power = Pin(7, Pin.OUT, value=1)
        self.cs = Pin(8, Pin.OUT, value=1)
        self.rst = Pin(12, Pin.OUT, value=1)
        self.busy = Pin(13, Pin.IN)
        self.irq = Pin(14, Pin.IN)
        self.spi = SPI(1, baudrate=2_000_000, polarity=0, phase=0,
                       sck=Pin(9), mosi=Pin(10), miso=Pin(11))
        sleep_ms(10)
        self.rst.value(0)
        sleep_ms(10)
        self.rst.value(1)
        sleep_ms(20)
        self.cmd(0x80, b'\x00')  # standby RC
        self.cmd(0x97, b'\x02\x00\x01\x40')  # DIO3 1.8 V, 5 ms TCXO startup
        self.cmd(0x89, b'\x7f')  # calibrate
        self.cmd(0x96, b'\x01')  # DC-DC regulator
        self.cmd(0x8a, b'\x01')  # LoRa packet type
        self.cmd(0x8b, params)
        self.reg_write(0x0740, b'\x14\x24')
        if self.reg_read(0x0740, 2) != b'\x14\x24':
            raise OSError('SX1262 sync word read-back failed')
        self.cmd(0x9d, b'\x01')  # DIO2 controls RF switch (V3) or FEM CPS (V4.3)
        self.cmd(0x8f, b'\x00\x00')  # TX/RX buffer bases
        self.reg_write(0x08d8, bytes((self.reg_read(0x08d8, 1)[0] | 0x1e,)))  # TX clamp erratum
        self.set_power(power)
        # SX1262 erratum: optimize TX modulation quality at BW other than 500k.
        v = self.reg_read(0x0889, 1)[0]
        self.reg_write(0x0889, bytes((v & ~4 if bw == 2 else v | 4,)))
        # IRQs: TxDone, RxDone, HeaderErr, CrcErr, Timeout -> DIO1.
        self.cmd(0x08, b'\x02\x63\x02\x63\x00\x00\x00\x00')
        if self.fem_enable:
            self.fem_enable.value(1)
        self.receive()

    def wait(self):
        start = ticks_ms()
        while self.busy.value():
            if ticks_diff(ticks_ms(), start) > 250:
                raise OSError('SX1262 BUSY timeout')
            if self.idle_hook: self.idle_hook()
            sleep_ms(1)

    def transfer(self, prefix, count=0):
        self.wait()
        self.cs.value(0)
        try:
            self.spi.write(prefix)
            result = self.spi.read(count, 0) if count else None
        finally:
            self.cs.value(1)
        self.wait()
        return result

    def cmd(self, op, args=b''):
        self.transfer(bytes((op,)) + args)

    def read(self, op, count):
        return self.transfer(bytes((op, 0)), count)

    def reg_write(self, addr, data):
        self.transfer(b'\x0d' + addr.to_bytes(2, 'big') + data)

    def reg_read(self, addr, n):
        return self.transfer(b'\x1d' + addr.to_bytes(2, 'big') + b'\x00', n)

    def tune(self, frequency):
        cal = calibration(frequency)
        if cal != self.calibrated:
            self.cmd(0x98, cal)
            self.calibrated = cal
        if frequency != self.frequency:
            self.cmd(0x86, (frequency * (1 << 25) // 32000000).to_bytes(4, 'big'))
            self.frequency = frequency

    def packet_params(self, n):
        self.cmd(0x8c, bytes((0, 8, 0, n, 1, 0)))

    def clear(self):
        self.cmd(0x02, b'\xff\xff')

    def receive(self):
        if self.fem_tx:
            self.fem_tx.value(0)
        self.cmd(0x80, b'\x00')
        self.tune(self.rx_frequency)
        self.packet_params(255)
        self.clear()
        self.cmd(0x82, b'\xff\xff\xff')  # continuous RX
        self.tx_deadline = None

    def set_power(self, drive):
        if type(drive) is not int or not -9 <= drive <= self.max_drive:
            raise ValueError('invalid drive')
        # FEM low/medium PA optimization up to +14; high-power PA for higher drive.
        mode = b'\x02\x02\x00\x01' if self.fem and drive <= 14 else b'\x04\x07\x00\x01'
        if mode != self.pa_mode:
            self.cmd(0x95, mode)
            self.pa_mode = mode
            self.reg_write(0x08e7, b'\x38')  # SX1262 OCP, 140 mA
        self.cmd(0x8e, bytes((drive & 255, 0x04)))

    def send(self, payload, power=None):
        if self.tx_deadline is not None:
            return 'radio busy'
        if not 1 <= len(payload) <= 255:
            return 'invalid packet length'
        self.cmd(0x80, b'\x00')
        self.tune(self.tx_frequency)
        self.set_power(self.default_power if power is None else power)
        self.packet_params(len(payload))
        self.transfer(b'\x0e\x00' + payload)
        self.clear()
        if self.fem_tx:
            self.fem_tx.value(1)
        self.tx_airtime = airtime_ms(len(payload), self.sf, self.bw, self.cr) + 2
        now = ticks_ms()
        # Long SF12 packets can exceed 10 s; radio timeout units are 15.625 us.
        timeout_ms = max(2000, int(self.tx_airtime) + 251)
        self.tx_deadline = ticks_add(now, timeout_ms + 100)
        try:
            self.cmd(0x83, (timeout_ms * 64).to_bytes(3, 'big'))
        except Exception:
            if self.fem_tx:
                self.fem_tx.value(0)
            raise
        return None

    def ready(self, now):
        # DIO1 is latched until IRQ flags are cleared. No SPI on idle passes.
        return (self.irq.value() or
                (self.tx_deadline is not None and ticks_diff(now,self.tx_deadline)>=0))

    def poll(self):
        if not self.irq.value():
            if self.tx_deadline is not None and ticks_diff(ticks_ms(), self.tx_deadline) >= 0:
                self.receive()
                return ('tx', 'timeout')
            return None
        irq = int.from_bytes(self.read(0x12, 2), 'big')
        self.clear()
        if self.tx_deadline is not None:
            if irq & 0x0201:
                self.receive()
                return ('tx', 'ok' if irq & 1 else 'timeout')
            return None
        if irq & 0x0060:
            return None  # CRC/header errors: continuous RX remains active
        if irq & 2:
            n, start = self.read(0x13, 2)
            data = self.transfer(bytes((0x1e, start, 0)), n)
            rssi, snr, _ = self.read(0x14, 3)
            return ('rx', data, -rssi/2, (snr-256 if snr >= 128 else snr)/4)
        if irq & 0x0200:
            self.receive()
        return None

    def close(self):
        if self.fem_tx:
            self.fem_tx.value(0)
        if self.fem_enable:
            self.fem_enable.value(0)
        try:
            self.cmd(0x80, b'\x00')
        finally:
            if self.fem_power:
                self.fem_power.value(0)

    def sleep(self):
        # SetSleep (cold start). Do not wait on BUSY after entering sleep.
        self.wait()
        self.cs.value(0)
        try:
            self.spi.write(b'\x84\x00')
        finally:
            self.cs.value(1)
