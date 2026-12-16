"""Host regression tests. Run from repository root:
python -m unittest discover -s tests -v
"""
import struct
import math
import tempfile
import time
import unittest
from pathlib import Path

# MicroPython tick primitives used at construction or by the mocked PPS.
if not hasattr(time, 'ticks_us'):
    time.ticks_us = lambda: 0
    time.ticks_ms = lambda: 0
    time.ticks_diff = lambda a, b: a-b
    time.ticks_add = lambda a, b: a+b

from timebase import Clock, US, Jitter, ScalarKalman
from clock_precision import benchmark, ntp_exponent
from clocksvc import dispersion_fixed, dispersion_ns, ntp_prefix_snapshot, ntp_reply, ntp_quality
from gnss import GNSS, command
from gnss_uart import negotiate, valid_nmea
from pages import PAGES, PAGE_ORDER, HTML_ROUTES, JSON_ROUTES, CSV_ROUTES
from store import Store, HEADER, csv_row
from net import Services

EPOCH = 1700000000


class Mono:
    def __init__(self): self.tick = 0
    def poll(self): return self.tick


class TimingTests(unittest.TestCase):
    def setUp(self):
        self.g = GNSS(gps_baud=9600, calibration_ms=3)
        self.mono = Mono()
        self.g.pps.poll = self.mono.poll
        self.g.pps.capture = 'SOFT'
        self.g.serial_label = lambda: 'NMEA SAT'

    def sample(self, i, edge=True, extra=40000):
        g = self.g
        start = (i+1)*US
        wire = 80000
        receipt = start+wire+extra
        self.mono.tick = receipt+50000
        g.pps.edges = (start, start-US) if edge else (None,None)
        tod = '%06d'%i
        g._gga_time = (tod,0,receipt,wire*1000,True,g.pps.sample(receipt))
        g._dated_time = (EPOCH+i,tod,self.mono.tick,'A')
        g._apply_gga_time()
        return start, receipt

    def test_wait_initial_nmea_pps_fallback_and_holdover(self):
        g = self.g
        self.assertIsNone(g.clock.now_us())
        self.assertEqual(g.clock_status(),'WAIT')
        self.assertEqual(ntp_quality(g)[:3],(3,16,-15))
        start, receipt = self.sample(0)
        self.assertEqual(g.clock.last_label,'NMEA SAT')
        self.assertEqual(g.clock.raw_offset_us,EPOCH*US+83000-receipt)
        self.sample(1)
        self.sample(2)
        self.assertEqual(g.clock.last_label,'PPS')
        self.assertEqual(g.gga_latency_ns,40000000)
        for i in range(3,12): self.sample(i,extra=40000+(i%2)*1000)
        self.assertGreater(g.gga_latency_samples,8)
        self.assertGreater(g.gga_latency_jitter_ns,0)
        learned = g.gga_latency_ns
        self.assertIsNotNone(g.clock.pps_jitter.us)
        start, receipt = self.sample(12,edge=False,extra=40000)
        self.assertEqual(g.clock.last_label,'NMEA SAT')
        self.assertEqual(g.gga_latency_ns,learned)
        self.assertEqual(g.clock.raw_offset_us,(EPOCH+12)*US+80000+learned//1000-receipt)
        self.assertLess(abs(g.clock.at(receipt)-((EPOCH+12)*US+receipt-start)),10000)
        self.sample(13,edge=False,extra=50000)
        self.assertGreater(g.clock.nmea_jitter.us,0)
        self.assertEqual(g.clock.systematic_uncertainty_us,
                         math.ceil(3*g.latency_sigma_us(g.clock.last_sample_us)))
        self.assertGreater(dispersion_ns(g.clock.state,self.mono.tick),0)
        self.mono.tick += 3000000
        self.assertEqual(g.clock_status(),'HOLDOVER')
        self.assertIsNotNone(g.clock.now_us())
        self.assertEqual(ntp_quality(g)[:3],(3,16,-15))

    def test_dated_sentence_without_gga_initializes_display_only(self):
        self.mono.tick = 200000
        self.g._date_sample(EPOCH,'120000',self.mono.tick,'A',250000000,96)
        self.assertEqual(self.g.clock.last_label,'NMEA')
        self.assertEqual(self.g.clock.now_us(),EPOCH*US+250000+100000+3000)
        self.assertFalse(self.g.clock.fresh(self.mono.tick))

    def test_ntp_packet_uses_snapshot_quality_in_both_paths(self):
        for i in range(4): self.sample(i)
        g = self.g
        request = bytes([0x23])+bytes(47)
        tick = self.mono.tick
        received = g.clock.at(tick)
        prefix = ntp_prefix_snapshot(request,received,g.clock.state,tick)
        packet = ntp_reply(request,received,g,transmit_us=received)
        self.assertEqual(len(packet),48)
        self.assertEqual(packet[:40],prefix)
        li_mode,stratum,poll,precision,delay,disp,refid = struct.unpack('!BBbbII4s',packet[:16])
        self.assertEqual((li_mode,stratum,precision,delay,refid),(0x24,1,-15,0,b'PPS\0'))
        self.assertGreater(disp,0)
        self.assertEqual(disp,dispersion_fixed(ntp_quality(g)[3]))
        self.assertGreater(dispersion_ns(g.clock.state,tick+US),dispersion_ns(g.clock.state,tick))
        self.mono.tick += 3*US
        self.assertIsNone(ntp_reply(request,received,g))

    def test_jitter_separates_sources(self):
        c = Clock(self.mono)
        for i,err in enumerate((0,10000,-10000)):
            c.update(EPOCH*US+i*US+err,i*US,'NMEA SAT')
        self.assertGreater(c.nmea_jitter.us,0)
        c.update(EPOCH*US+3*US,3*US,'PPS')
        self.assertIsNone(c.pps_jitter.us)
        c.update(EPOCH*US+4*US+500,4*US,'PPS')
        self.assertEqual(c.pps_jitter.us,500)
        self.assertGreaterEqual(c.uncertainty_us,c.precision_us)
        self.assertEqual(c.systematic_uncertainty_us,0)


class KalmanTests(unittest.TestCase):
    def test_scalar_convergence_and_ageing(self):
        k = ScalarKalman(0, 10000, 4)
        for _ in range(100):
            k.predict(1)
            k.update(20, 100)
        self.assertAlmostEqual(k.value,20,places=3)
        self.assertLess(k.variance,100)
        self.assertGreater(k.predicted_variance(60),k.variance)

    def test_phase_posterior_and_frequency_adaptation(self):
        mono = Mono()
        c = Clock(mono)
        for i in range(1201):
            c.update(EPOCH*US+i*US+i*12,i*US,'PPS',1000)
        self.assertLess(abs(c.frequency_ppb-12000),1500)
        self.assertGreaterEqual(c.frequency_interval_us,60*US)
        self.assertLess(c.posterior_phase_sigma_us,c.measurement_sigma_us)
        self.assertGreaterEqual(c.uncertainty_us,1000)
        old_rate = c.frequency_ppb
        for i in range(1201,8401):
            c.update(EPOCH*US+i*US+1200*12+(i-1200)*24,i*US,'PPS',1000)
        self.assertGreater(c.frequency_ppb,old_rate)
        self.assertLess(abs(c.frequency_ppb-24000),2500)
        self.assertGreater(c.frequency_filter.updates,0)

    def test_both_sources_use_adaptive_phase_gain(self):
        c = Clock(Mono())
        for i in range(20):
            c.update(EPOCH*US+i*US+(i%2)*1000,i*US,'PPS',1000)
        pps = c.filter_diagnostics['phase_sources']['PPS']
        self.assertGreater(pps['updates'],0)
        self.assertGreater(pps['gain'],0)
        self.assertLess(pps['gain'],1)
        resets = c.phase_resets
        tick = 20*US
        prior = c.at(tick)
        c.update(prior+20000,tick,'NMEA SAT',5000)
        self.assertEqual(c.phase_resets,resets)
        self.assertGreater(c.anchor_us,prior)
        self.assertLess(c.anchor_us,prior+20000)
        nmea = c.filter_diagnostics['phase_sources']['NMEA']
        self.assertEqual(nmea['updates'],1)
        self.assertGreater(nmea['gain'],0)
        self.assertLess(nmea['gain'],pps['gain'])
        self.assertEqual(c.filter_diagnostics['phase_sources']['PPS'],pps)
        for i in range(21,40):
            c.update(EPOCH*US+i*US+(i%2)*1000,i*US,'NMEA SAT',5000)
        prior = c.at(40*US)
        c.update(prior+1000,40*US,'PPS',1000)
        self.assertEqual(c.phase_resets,resets)
        self.assertEqual(c.phase_source_switches,2)
        self.assertEqual(c.filter_diagnostics['phase_source'],'PPS')
        self.assertGreater(c.filter_diagnostics['phase_sources']['NMEA']['updates'],1)

    def test_gap_is_predicted_without_forced_phase_reset(self):
        c = Clock(Mono())
        c.update(EPOCH*US,US,'PPS',1000)
        prior = c.at(5*US)
        c.update(prior+1000,5*US,'PPS',1000)
        self.assertEqual(c.phase_resets,1)
        self.assertGreater(c.anchor_us,prior)
        self.assertLess(c.anchor_us,prior+1000)
        self.assertIsNone(c.filter_diagnostics['phase_reset_reason'])
        c.update(c.at(6*US)+300000,6*US,'PPS',1000)
        self.assertEqual(c.phase_resets,2)
        self.assertEqual(c.filter_diagnostics['phase_reset_reason'],'discontinuity')

    def test_pps_dispersion_converges_below_legacy_floor(self):
        c = Clock(Mono(),precision=-17)
        for i in range(300):
            c.update(EPOCH*US+i*US,i*US,'PPS')
        self.assertEqual(c.systematic_uncertainty_us,0)
        self.assertLess(c.uncertainty_us,1000)
        self.assertGreaterEqual(c.uncertainty_us,c.precision_us)
        self.assertEqual(c.filter_diagnostics['dispersion_at_reference_us'],
                         c.uncertainty_us)
        self.assertAlmostEqual(c.measurement_sigma_us,c.precision_us,places=3)

    def test_uncalibrated_latency_prior_then_covariance(self):
        g = GNSS()
        self.assertIsNone(g.latency_diagnostics(0))
        initial = g.latency_sigma_us(0)
        self.assertGreater(initial,80000)
        for i in range(1,301):
            g._learn_latency(20000,i*US)
        calibrated = g.latency_sigma_us(300*US)
        self.assertLess(3*calibrated,5000)
        self.assertGreater(g.latency_sigma_us(3600*US),calibrated)
        g.set_baud(115200)
        self.assertEqual(g.latency_sigma_us(3600*US),initial)

    def test_uncalibrated_nmea_cannot_learn_absolute_bias(self):
        c = Clock(Mono())
        for i in range(300):
            c.update(EPOCH*US+i*US,i*US,'NMEA SAT')
        self.assertGreaterEqual(c.uncertainty_us,250000)
        self.assertLess(c.posterior_phase_sigma_us,1000)

    def test_rejected_latency_does_not_inflate_jitter(self):
        g = GNSS()
        for i in range(1,30):
            g._learn_latency(40000+i%2*1000,i*US)
        before = g.gga_latency_jitter_ns
        estimate = g.gga_latency_ns
        initial = g.latency_diagnostics(29*US)
        g._learn_latency(300000,30*US)
        self.assertEqual(g.gga_latency_rejected,1)
        self.assertEqual(g.gga_latency_jitter_ns,before)
        self.assertEqual(g.gga_latency_ns,estimate)
        self.assertGreater(g.latency_diagnostics(300*US)['predicted_sigma_us'],
                           initial['predicted_sigma_us'])

    def test_precision_in_snapshot_and_packet(self):
        c = Clock(Mono(),precision=-17)
        c.update(EPOCH*US,US,'PPS',1000)
        packet = ntp_prefix_snapshot(bytes([0x23])+bytes(47),EPOCH*US,c.state,US)
        self.assertEqual(struct.unpack('!BBbbII4s',packet[:16])[3],-17)
        self.assertEqual(c.state[7],-17)

    def test_benchmark_restores_frequency_and_handles_unsupported_speed(self):
        class FakeMachine:
            hz = 160000000
            def freq(self, hz=None):
                if hz == 240000000: raise ValueError('unsupported')
                if hz is not None: self.hz = hz
                return self.hz
        class FakeTimer:
            tick = 0
            def ticks_us(self):
                self.tick += 4
                return self.tick
            def ticks_diff(self,a,b): return a-b
        m = FakeMachine()
        result = benchmark(m,FakeTimer(),samples=16)
        self.assertEqual(m.freq(),160000000)
        self.assertEqual(result['restored_hz'],160000000)
        self.assertEqual(result['frequencies']['80']['ticks_us']['min_positive_delta_ns'],4000)
        self.assertIsNone(result['frequencies']['160']['ticks_ns'])
        self.assertIn('error',result['frequencies']['240'])
        self.assertEqual(result['ntp_precision'],-17)
        self.assertEqual(ntp_exponent(1000000000),0)
        self.assertEqual(ntp_exponent(500000000),-1)
        self.assertEqual(ntp_exponent(500000001),0)


class UARTNegotiationTests(unittest.TestCase):
    class Timer:
        now = 0
        def ticks_ms(self): return self.now
        def ticks_diff(self,a,b): return a-b
        def sleep_ms(self,ms): self.now += ms

    class UART:
        def __init__(self, receiver_baud, accepts=True):
            self.receiver_baud = receiver_baud
            self.accepts = accepts
            self.baud = 0
            self.writes = []
            self.line = command('GNGGA,120000.00,,,,,0,00,99.9,,,,,,')
        def set_baud(self,baud): self.baud = baud
        def read(self,n):
            return self.line if self.baud == self.receiver_baud else None
        def write(self,data):
            self.writes.append(data)
            if self.accepts and data == command('PCAS01,5'):
                self.receiver_baud = 115200
            return len(data)

    def test_cold_start_switch_and_checksum(self):
        u = self.UART(9600)
        r = negotiate(u,u.set_baud,115200,self.Timer(),timeout_ms=50)
        self.assertEqual(u.writes,[b'$PCAS01,5*19\r\n'])
        self.assertEqual(r['detected_baud'],9600)
        self.assertEqual(r['baud'],115200)
        self.assertTrue(r['verified'])
        self.assertTrue(r['changed'])

    def test_warm_reset_does_not_send_command(self):
        u = self.UART(115200)
        r = negotiate(u,u.set_baud,115200,self.Timer(),timeout_ms=50)
        self.assertEqual(u.writes,[])
        self.assertEqual(r['state'],'already_target')
        self.assertTrue(r['verified'])

    def test_failed_switch_falls_back(self):
        u = self.UART(9600,accepts=False)
        r = negotiate(u,u.set_baud,115200,self.Timer(),timeout_ms=50)
        self.assertEqual(r['state'],'fallback')
        self.assertEqual(u.baud,9600)
        self.assertTrue(r['verified'])
        self.assertFalse(r['changed'])

    def test_write_error_rechecks_original_baud(self):
        class FailingUART(self.UART):
            def write(self,data):
                raise OSError('UART write failed')
        u = FailingUART(9600)
        r = negotiate(u,u.set_baud,115200,self.Timer(),timeout_ms=50)
        self.assertEqual(r['state'],'fallback')
        self.assertEqual(r['baud'],9600)
        self.assertTrue(r['verified'])
        self.assertIn('write_error',r)

    def test_silent_receiver_is_not_reported_verified(self):
        u = self.UART(None)
        r = negotiate(u,u.set_baud,115200,self.Timer(),timeout_ms=50)
        self.assertFalse(r['verified'])
        self.assertEqual(r['baud'],9600)
        self.assertEqual(u.writes,[])

    def test_valid_nmea_excludes_echo_and_bad_checksum(self):
        self.assertTrue(valid_nmea(command('GNGGA,120000')[:-1]))
        self.assertFalse(valid_nmea(command('PCAS01,5')[:-1]))
        self.assertFalse(valid_nmea(b'$GNGGA,120000*00'))

    def test_speed_change_invalidates_latency_and_ntp(self):
        g = GNSS()
        g._learn_latency(20000,US)
        g.clock.update(EPOCH*US,US,'PPS',1000)
        g.set_baud(115200)
        self.assertEqual(g.gps_baud,115200)
        self.assertIsNone(g.gga_latency_ns)
        self.assertEqual(g.gga_latency_samples,0)
        self.assertIsNone(g.latency_diagnostics(US))
        self.assertEqual(g.clock.last_label,'HOLDOVER')
        self.assertFalse(g.clock.fresh(US))


class TrackTests(unittest.TestCase):
    def test_recent_archive_and_ring(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'track.csv'
            archived = [(EPOCH+i*60,470000000+i,150000000,30000) for i in range(5)]
            path.write_bytes(HEADER+b''.join(csv_row(r) for r in archived))
            s=Store(max_records=4,memory=256*1024,archive=str(path))
            ram=[(EPOCH+i*60,470000000+i,150000000,30000) for i in range(5,8)]
            for r in ram: s.add(*r)
            expected = [csv_row(r).decode().strip() for r in reversed((archived+ram)[-6:])]
            self.assertEqual(s.recent(),expected)
            self.assertEqual(b''.join(s.csv()),HEADER+b''.join(csv_row(r) for r in archived+ram))
            self.assertEqual(s.recent(0),[])

    def test_ring_wrap(self):
        s=Store(max_records=4,memory=256*1024)
        records=[(EPOCH+i*60,470000000+i,150000000,30000) for i in range(8)]
        for r in records: s.add(*r)
        self.assertEqual(s.recent(),[csv_row(r).decode().strip() for r in reversed(records[-4:])])


class FakeClient:
    def __init__(self,path):
        self.buf=b'GET '+path+b' HTTP/1.1\r\n\r\n'
        self.output=b''
    def write(self,data): self.output+=data
    def stream(self,source):
        for chunk in source: self.write(chunk)


class RouteTests(unittest.TestCase):
    def test_page_order_and_routes(self):
        order=[PAGES[i-1][0] for i in PAGE_ORDER]
        self.assertEqual(order,['TIME','TIME STAT','SYS STAT','SYS STAT 2','SYS LOG','LORA','LORA STAT','NAV','NAV ECEF','NAV ECI','NAV STAT','NAV SKY','NAV TRACK','ASTRO SUN','ASTRO MOON'])
        svc=Services.__new__(Services)
        svc.webui=None
        svc.status_json=lambda path: {'endpoint':path}
        svc.page_text=lambda page: PAGES[page-1][0]
        svc.store=Store(max_records=1,memory=256*1024)
        for title,html,route in PAGES:
            c=FakeClient(html.encode())
            svc.http(c)
            self.assertIn(b'200 OK',c.output)
            self.assertIn(b'<h1>'+title.encode()+b'</h1>',c.output)
            self.assertIn(route.encode(),c.output)
        for path in JSON_ROUTES:
            c=FakeClient(path)
            svc.http(c)
            self.assertIn(b'Content-Type: application/json',c.output)
            self.assertIn(path,c.output)
        for path in CSV_ROUTES:
            c=FakeClient(path)
            svc.http(c)
            self.assertIn(b'Content-Type: text/csv',c.output)
            self.assertIn(HEADER,c.output)
        for path in (b'/1',b'/send',b'/performance.json',b'/position.json'):
            c=FakeClient(path)
            svc.http(c)
            self.assertIn(b'404 Not Found',c.output)


if __name__ == '__main__':
    unittest.main()
