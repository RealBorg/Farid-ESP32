"""Validated, opt-in JSON overrides; no executable config or arbitrary file access."""
import os, json
from power import settings as power_settings
from hardware import Board
from rfparams import settings as rf_settings
from store import DEFAULT_TRACK_RECORDS

PATH='/frd-settings.json'
# Explicit allowlist. Hardware, ports, calibration and paths stay in config.py.
FIELDS=(('WIFI_SSID','Wi-Fi SSID','text'),('WIFI_PASSWORD','Wi-Fi password','secret'),
        ('IP','IPv4 address','ip'),('NETMASK','Netmask','ip'),('GATEWAY','Gateway','ip'),('DNS','DNS server','ip'),
        ('LORA_FREQ','Legacy shared frequency (Hz; 0=channels)','int'),
        ('LORA_TXCH','LoRa TX channel (0..80)','int'),('LORA_RXCH','LoRa RX channel (0..80)','int'),
        ('LORA_SF','LoRa spreading factor (7..12)','int'),('LORA_BW','LoRa BW (0=125,1=250,2=500 kHz)','int'),('LORA_CR','LoRa CR (1..4)','int'),('LORA_PWR','Default nominal connector power (dBm)','int'),
        ('LORA_NETID','Default NETID (0..255)','int'),('LORA_ADDR','Default ADDR (0..65535)','int'),('LORA_TX_ENABLED','LoRa TX enabled','bool'),
        ('POSITION_BEACON_INTERVAL','Beacon interval (seconds; 0 = off)','int'),('POSITION_BEACON_PSK','AES-SIV PSK','secret'),
        ('TRACK_MAX_RECORDS','RAM track point limit','int'))
DEFAULTS={'POSITION_BEACON_INTERVAL':0,'POSITION_BEACON_PSK':'','TRACK_MAX_RECORDS':DEFAULT_TRACK_RECORDS,'LORA_PWR':14,'LORA_NETID':0,'LORA_ADDR':0,'LORA_FREQ':0,'LORA_TXCH':18,'LORA_RXCH':18,'LORA_SF':7,'LORA_BW':0,'LORA_CR':1}


def current(c):
    return {k:getattr(c,k,DEFAULTS.get(k)) for k,_,_ in FIELDS}


def validate(values,c):
    for k,_,kind in FIELDS:
        v=values[k]
        if kind=='bool' and type(v) is not bool: raise ValueError(k)
        if kind=='int' and type(v) is not int: raise ValueError(k)
        if kind=='float' and (type(v) not in (int,float) or not 0<v<10001): raise ValueError(k)
        if kind=='ip':
            if v=='' and k in ('IP','NETMASK','GATEWAY','DNS'): continue
            if not isinstance(v,str) or len(v.split('.'))!=4 or any(not x.isdigit() or not 0<=int(x)<=255 for x in v.split('.')): raise ValueError(k)
        if kind in ('text','secret'):
            if v is None and k=='WIFI_PASSWORD': continue
            if not isinstance(v,str) or len(v.encode())>(32 if k=='WIFI_SSID' else 256): raise ValueError(k)
    if not values['WIFI_SSID']: raise ValueError('SSID empty')
    addresses=[values[k] for k in ('IP','NETMASK','GATEWAY')]
    if any(addresses) and not all(addresses): raise ValueError('incomplete static IPv4')
    if values['NETMASK']:
        mask=0
        for x in values['NETMASK'].split('.'): mask=(mask<<8)|int(x)
        inverse=mask^0xffffffff
        if inverse & (inverse+1): raise ValueError('non-contiguous netmask')
    if not 0<=values['POSITION_BEACON_INTERVAL']<=86400*365: raise ValueError('beacon interval')
    if values['TRACK_MAX_RECORDS']<0: raise ValueError('track record limit')
    # Technician-controlled parameters: hardware limits, not regulatory certification.
    class RFConfig:
        pass
    rf=RFConfig()
    for k in ('LORA_RF_MIN_HZ','LORA_RF_MAX_HZ','LORA_ANTENNA_GAIN_DBD','LORA_FEED_LOSS_DB'):
        if hasattr(c,k): setattr(rf,k,getattr(c,k))
    for k,v in values.items(): setattr(rf,k,v)
    rf_settings(rf)
    power_settings(rf, Board(c))
    return values


def read(c,path=PATH):
    base=current(c)
    try:
        with open(path,'r') as f: raw=f.read(4097)
    except OSError as e:
        if e.args and e.args[0]==2: return base
        raise
    if len(raw)>4096: raise ValueError('settings too large')
    obj=json.loads(raw)
    if isinstance(obj,dict):
        for k in ('LORA_ERP_MW','LORA_DUTY_FRACTION','LORA_ERP_MARGIN_DB','STORE_MAX_BYTES','STORE_ROTATE','POWER_SOURCE','USB_SENSE_PIN','USB_SENSE_ACTIVE','STORE_ENABLED','STORE_RAM_BYTES','STORE_MAX_RECORDS','STORE_HTTP','CPU_FREQ','WIFI_PM','SCREEN_OFF_USB','SCREEN_OFF_BATTERY'): obj.pop(k,None)
    if not isinstance(obj,dict) or any(k not in base for k in obj): raise ValueError('unknown configuration key')
    base.update(obj)
    return validate(base,c)


def load(c,path=PATH):
    # No override file: preserve original local config behavior.
    try:
        os.stat(path)
    except OSError as e:
        if e.args and e.args[0]==2: return
        raise
    values=read(c,path)
    for k,v in values.items(): setattr(c,k,v)


def save(c,form,path=PATH):
    values=read(c,path)
    previous=values.copy()
    allowed=['token']+[k for k,_,_ in FIELDS]+[k+'_clear' for k,_,kind in FIELDS if kind=='secret']
    if any(k not in allowed for k in form): raise ValueError('unknown configuration key')
    for k,_,kind in FIELDS:
        if kind=='secret':
            if form.get(k+'_clear')=='1': values[k]=None if k=='WIFI_PASSWORD' else ''
            elif form.get(k): values[k]=form[k]
        elif k in form:
            v=form[k]
            if kind=='bool':
                if v not in ('0','1'): raise ValueError(k)
                v=v=='1'
            elif kind=='int': v=int(v)
            elif kind=='float': v=float(v)
            values[k]=v
    validate(values,c)
    if values == previous: return values  # no flash writes for unchanged form
    # Atomic rename on supported filesystem. Never delete existing settings first.
    with open(path+'.tmp','w') as f: json.dump(values,f)
    if hasattr(os,'sync'): os.sync()
    os.rename(path+'.tmp',path)
    if hasattr(os,'sync'): os.sync()
    return values
