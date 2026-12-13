"""UTC bucket arithmetic; portable Unix timestamps on 1970/2000 ports."""
import time
OFFSET = 946684800 if time.gmtime(0)[0] == 2000 else 0

def unix_seconds(port_seconds):
    return int(port_seconds) + OFFSET

def utc(seconds):
    return time.gmtime(int(seconds)-OFFSET)

def valid(seconds):
    return 1577836800 <= seconds < 4102444800

def stamp(seconds):
    return '%04d-%02d-%02dT%02d:%02d:%02d' % utc(seconds)[:6]

def bucket(seconds, interval):
    return int(seconds)//interval*interval

def minute_name(seconds):
    return stamp(seconds)[:16]+'.json'

def hour_name(seconds):
    return stamp(seconds)[:13]+'.json'
