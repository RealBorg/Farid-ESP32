"""Read-only structured snapshots; no file IO or persistent state."""
from rfparams import BW_HZ
import gc, sys, machine, json
from gnss_data import decimal_us, text
from scheduler import utc, OFFSET
from timebase import NS, iso_ns
from sysstat import VERSION
from clocksvc import ntp_quality, dispersion_fixed
from pages import JSON_PATHS

PATHS = JSON_PATHS

def system(a,c):
    try: used,free=gc.mem_alloc(),gc.mem_free()
    except (AttributeError,TypeError): used=free=None
    try: freq=machine.freq()//1000000
    except (AttributeError,OSError,TypeError): freq=None
    return {'battery':{'voltage':a.battery,'percent':None if a.battery is None else int(a.battery_pct()[:-1])},
            'net':{'ip':a.wifi_status if a.wifi_mode=='AP' or a.wlan.isconnected() else None,
                   'mode':a.wifi_mode,'services':a.svc_text()},
            'frequency':freq,'temperature':getattr(a,'temperature',None),'uptime':a.gps.uptime()//1000,
            'memory':{'available':used+free if used is not None else None,'free':free,'used':used}}

def system_static(a,c):
    version='.'.join(str(x) for x in sys.implementation.version[:3])
    return {'hardware':'Heltec '+a.board.name,'cpu':'ESP32-S3',
            'os':'MicroPython '+version,'software':'Farid '+VERSION,'ssid':c.WIFI_SSID}

def storage(a):
    if not hasattr(a,'store'): return None
    return a.store.manifest() if a.store else None

def finite(v):
    return v if v is not None and -float('inf')<v<float('inf') else None

def snapshot(a,c,path):
    g=a.gps
    if path in ('/time.json','/time_stat.json'):
        clock=g.clock; tick=g.pps.poll(); us=clock.at(tick)
        ns=None if us is None else us*1000
        out=dict(zip(('year','month','day','hour','minute','second'),utc(us//1000000+OFFSET)[:6])) if us is not None else {}
        out.update(time=None if us is None else us//1000000+OFFSET,iso8601=iso_ns(ns),
                   microsecond=None if us is None else us%1000000,available=us is not None,source=g.clock_status())
        if path=='/time.json': return out
        li,stratum,precision,dispersion,refid,reference,state=ntp_quality(g)
        out.update(timebase='ticks_us',
                   clock_precision=getattr(a,'clock_precision',None),
                   kalman=clock.filter_diagnostics,
                   latency_kalman=g.latency_diagnostics(tick),
                   latency_calibrated=g.gga_latency_ns is not None,
                   latency_calibration_sigma_us=g.latency_sigma_us(tick),
                   gps_baud=g.gps_baud,
                   gps_uart=getattr(a,'gps_uart_status',None),
                   wire_delay_us=g.wire_delay_us,
                   manual_calibration_us=g.calibration_ns//1000,
                   learned_latency_us=None if g.gga_latency_ns is None else g.gga_latency_ns//1000,
                   effective_latency_us=(g.calibration_ns if g.gga_latency_ns is None else g.gga_latency_ns)//1000,
                   total_nmea_delay_us=None if g.wire_delay_us is None else g.wire_delay_us+(g.calibration_ns if g.gga_latency_ns is None else g.gga_latency_ns)//1000,
                   latency_jitter_us=None if g.gga_latency_jitter_ns is None else g.gga_latency_jitter_ns//1000,
                   latency_samples=g.gga_latency_samples,latency_rejected=g.gga_latency_rejected,
                   pps_jitter_us=clock.pps_jitter.us,nmea_jitter_us=clock.nmea_jitter.us,
                   pps_jitter_samples=clock.pps_jitter.samples,nmea_jitter_samples=clock.nmea_jitter.samples,
                   uncertainty_us=clock.uncertainty_us,offset_us=None if clock.offset_us is None else clock.offset_us+OFFSET*1000000,raw_offset_us=None if clock.raw_offset_us is None else clock.raw_offset_us+OFFSET*1000000,
                   frequency_ppb=clock.frequency_ppb,frequency_interval_seconds=clock.frequency_interval_us//1000000,
                   accumulated_correction_us=clock.accumulated_correction_us,phase_correction_us=clock.phase_correction_us,rate_correction_us=clock.rate_correction_us,
                   pps=list(g.pps.info()),satellite_signals=g.signal_count(),fix_mode=g.nav_mode(),
                   age_seconds=None if clock.last_sample_us is None else (tick-clock.last_sample_us)/1000000,
                   ntp_available=clock.fresh(tick),
                   ntp={'state':state,'stratum':stratum,'leap':li,'precision':precision,
                        'root_dispersion_ns':dispersion,'root_dispersion_fixed':dispersion_fixed(dispersion),'reference_id':refid.decode().strip('\0'),
                        'phase_residual_us':clock.phase_residual_us})
        return out
    if path=='/gnss.json':
        out=g.diagnostics.data.copy(); c=g.clock; tick=g.pps.poll()
        out.update(timebase='ticks_us',first_sentence=g.first,date_source=g.date_source,
                   gnss_standby=getattr(a,'gnss_standby',False),
                   satellites_received=int(bool(g.signal_count())),ntp_available=c.fresh(tick),
                   offset_us=c.offset_us,raw_offset_us=c.raw_offset_us,delay_us=g.wire_delay_us,
                   manual_calibration_us=g.calibration_ns//1000,
                   learned_latency_us=None if g.gga_latency_ns is None else g.gga_latency_ns//1000,
                   latency_jitter_us=None if g.gga_latency_jitter_ns is None else g.gga_latency_jitter_ns//1000,
                   calibration_us=(g.calibration_ns if g.gga_latency_ns is None else g.gga_latency_ns)//1000,offset_age_us=None if c.last_sample_us is None else tick-c.last_sample_us,
                   received_us=c.last_sample_us,reference_timestamp_us=None if c.reference_us is None else c.reference_us+OFFSET*1000000,
                   gpstime_us=None if c.last_sample_us is None else c.raw_offset_us+c.last_sample_us+OFFSET*1000000,
                   clock_state=g.clock_status())
        out['gsv_signals']={}
        for (talker,sig),sats in g.diagnostics.bands.items():
            out['gsv_signals'].setdefault(text(talker.lower()),{})[text(sig) or 'legacy']=sats
        sod=g.sample_sod_us
        if sod is not None:
            second, frac=divmod(sod,1000000)
            out.update(hour=second//3600,minute=second//60%60,second=second%60)
        else: frac=None
        # All GNSS JSON absolute times use Unix epoch, offsets use same basis.
        for key in ('offset_us','raw_offset_us'):
            if out[key] is not None: out[key]+=OFFSET*1000000
        seconds={'fraction':frac,'received':out['received_us'],'gpstime':out['gpstime_us'],
                 'offset':out['offset_us'],'raw_offset':out['raw_offset_us'],
                 'delay':out['delay_us'],'calibration':out['calibration_us']}
        return (json.dumps(out)[:-1]+''.join(',"%s":%s'%(k,decimal_us(v)) for k,v in seconds.items())+'}').encode()
    if path=='/sys_stat.json': return system(a,c)
    if path=='/sys_stat_2.json': return system_static(a,c)
    if path=='/lora.json':
        return {'messages':[{'time':m[6] if len(m)>6 else None,'text':m[8] if len(m)>8 else m[1],'rssi':m[2],'snr':m[3],'encrypted':m[7], 'netid':m[9], 'addr':m[10], 'raw_hex':''.join('%02X' % v for v in m[11]), 'display':m[1]} for m in a.messages]}
    if path=='/lora_stat.json':
        p=a.tx_power; b=a.beacon
        rf=getattr(a,'rf',None)
        tx,rx,sf,bw,cr=rf if rf else (None,None,None,None,None)
        return {'frequency':rx/1000000 if rf else None,'tx_frequency':tx/1000000 if rf else None,'rx_frequency':rx/1000000 if rf else None,
                'cr':'4/%d'%(cr+4) if rf else None,'sf':sf,'bandwidth':BW_HZ[bw]/1000 if rf else None,'netid':c.LORA_NETID,'addr':c.LORA_ADDR,
                'power':{'dBm':p[1] if p else None,'mW':p[2] if p else None,'conducted_mW':10**(p[1]/10) if p else None,'drive_dBm':p[0] if p else None,'requested_dBm':getattr(c,'LORA_PWR',None)},
                'state':a.radio_status,'tx_enabled':bool(c.LORA_TX_ENABLED and a.radio and not getattr(a,'tx_power_error',None)),'beacon':{'interval':b.interval,'encrypted':b.encrypted,'status':b.status}}
    if path=='/nav.json':
        r=a.position_record(); live=a.live_position()
        return {'latitude':r['lat'] if r else None,'longitude':r['lng'] if r else None,'altitude':r['alt'] if r else None,
                'velocity_kmh':r.get('speed_kmh') if r and live else None,
                'course_deg':r.get('course_deg') if r and live else None,
                'time':r['time'] if r else None,'live':bool(live)}
    if path=='/nav_stat.json':
        r=a.position_record(); mode=a.mode()
        return {'hdop':finite(g.hdop) if mode!='NONE' else None,'vdop':finite(g.vdop) if mode!='NONE' else None,
                'mode':mode,'satellites':{'used':g.sats if mode!='NONE' else 0,'total':len(g.satellite_rows())},
                'last_fix':r['time'] if r else None,'live':bool(a.live_position()),
                'gps_enabled':a.gnss_enabled,'gnss_standby':getattr(a,'gnss_standby',False)}
    if path=='/nav_ecef.json': return a.position.ecef()
    if path=='/nav_eci.json': return a.position.eci()
    if path=='/astro_sun.json': return {'sun':a.position.sun()}
    if path=='/astro_moon.json': return {'moon':a.position.moon()}
    if path=='/nav_sky.json':
        names={'G':'GPS','U':'GPS','C':'BeiDou','R':'GLONASS','J':'QZSS','E':'Galileo','I':'NavIC','N':'Mixed GNSS'}
        return {'satellites':[{'constellation':names.get(k,k),'prn':'%02d'%int(p),'azimuth':az,'elevation':el,'signal':snr} for k,p,el,az,snr in g.satellite_rows()]}
    if path=='/sys_log.json': return {'messages':a.log.records()}
    raise ValueError('unknown endpoint')
