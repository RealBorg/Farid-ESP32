"""Nominal connector output, not measured RF/ERP. KCT8103L gain model
from Heltec ESP32 sx126x.c; low-drive extrapolation is uncalibrated.
"""
GAIN = (13,)*14 + (12,12,11,11,10,9,8,7)


def bounds(fem):
    # No verified TX bypass on V4.3: -9 drive + estimated 13 dB gain.
    return (4,28) if fem else (-9,22)


def estimate(drive, antenna_dbd=0, feed_loss_db=0, fem=True):
    if type(drive) is not int or not -9 <= drive <= (21 if fem else 22):
        raise ValueError('drive outside board PA configuration')
    conducted = drive + (GAIN[max(0,drive)] if fem else 0)
    erp = conducted + antenna_dbd - feed_loss_db
    return conducted, 10**(erp/10)


def select(requested=14, antenna_dbd=0, feed_loss_db=0, fem=True):
    lo, hi = bounds(fem)
    if type(requested) is not int or not lo <= requested <= hi:
        raise ValueError('pwr must be %d..%d dBm on this board' % (lo,hi))
    if not (-30 <= antenna_dbd <= 30 and 0 <= feed_loss_db <= 30):
        raise ValueError('invalid antenna gain or feed loss')
    # First exact match minimizes SX1262 drive in the FEM saturation region.
    for drive in range(-9, (21 if fem else 22)+1):
        conducted, mw = estimate(drive, antenna_dbd, feed_loss_db, fem)
        if conducted == requested:
            return drive, conducted, mw
    raise ValueError('requested nominal output unavailable')


def settings(c, board=None, requested=None):
    if board is None:
        from hardware import Board
        board = Board(c)
    return select(getattr(c,'LORA_PWR',14) if requested is None else requested,
                  getattr(c,'LORA_ANTENNA_GAIN_DBD',0),
                  getattr(c,'LORA_FEED_LOSS_DB',0), board.fem)
