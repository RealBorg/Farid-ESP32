"""Portable MicroPython equivalents of basic /proc information."""
import gc
import sys
import machine

VERSION = '0.31.0'


def uptime_text(ms):
    minutes = max(0,ms)//60000
    hours, minutes = divmod(minutes,60)
    return '%dh%02dm' % (hours,minutes)


def lines(uptime, board):
    try:
        used,free=gc.mem_alloc(),gc.mem_free()
        mem='%d%%' % (100*used//(used+free)) if used+free else 'n/a'
    except (AttributeError, TypeError):
        mem='n/a'
    try: mhz='%dMHz' % (machine.freq()//1000000)
    except (AttributeError, OSError, TypeError): mhz='n/a'
    try: version='.'.join(str(x) for x in sys.implementation.version[:3])
    except AttributeError: version='unknown'
    return ['UP: '+uptime_text(uptime)+' MEM: '+mem,
            'HW: Heltec '+board, 'ESP32-S3 '+mhz,
            'SW: MicroPython '+version, 'Farid '+VERSION]
