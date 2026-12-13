"""Pure LoRa parameter validation and timing, Waveshare HF channel numbering."""
BW_HZ = (125000, 250000, 500000)
BW_CODE = (4, 5, 6)


def channel_frequency(channel):
    if type(channel) is not int or not 0 <= channel <= 80:
        raise ValueError('LoRa channel must be 0..80')
    return (850 + channel) * 1000000


def modulation(sf, bw, cr):
    if type(sf) is not int or not 7 <= sf <= 12:
        raise ValueError('LoRa SF must be 7..12')
    if type(bw) is not int or not 0 <= bw <= 2:
        raise ValueError('LoRa BW must be 0..2')
    if type(cr) is not int or not 1 <= cr <= 4:
        raise ValueError('LoRa CR must be 1..4')
    ldro = int((1 << sf) * 1000 >= 16 * BW_HZ[bw])
    return bytes((sf, BW_CODE[bw], cr, ldro))


def airtime_ms(n, sf=7, bw=0, cr=1):
    # Explicit header, CRC on, 8-symbol preamble, SF7..12.
    ldro = modulation(sf, bw, cr)[3]
    denominator = 4 * (sf - 2 * ldro)
    groups = max(0, (8*n - 4*sf + 44 + denominator - 1) // denominator)
    return (20.25 + groups * (cr + 4)) * (1 << sf) * 1000 / BW_HZ[bw]


def calibration(frequency):
    # Semtech image-calibration parameters use 4 MHz units; floor/ceil.
    # A local interval around each carrier includes all supported bandwidths.
    return bytes(((frequency - 2000000) // 4000000,
                  (frequency + 2000000 + 3999999) // 4000000))


def settings(c):
    sf, bw, cr = (getattr(c, 'LORA_SF', 7), getattr(c, 'LORA_BW', 0), getattr(c, 'LORA_CR', 1))
    modulation(sf, bw, cr)
    txch, rxch = getattr(c, 'LORA_TXCH', 18), getattr(c, 'LORA_RXCH', 18)
    tx, rx = channel_frequency(txch), channel_frequency(rxch)
    legacy = getattr(c, 'LORA_FREQ', 0)
    if type(legacy) is not int:
        raise ValueError('LORA_FREQ must be integer Hz or 0')
    if legacy:
        tx = rx = legacy
    lo = getattr(c, 'LORA_RF_MIN_HZ', 863000000)
    hi = getattr(c, 'LORA_RF_MAX_HZ', 870000000)
    if not (850000000 <= lo <= hi <= 930000000 and lo <= tx <= hi and lo <= rx <= hi):
        raise ValueError('TX/RX outside declared board RF tuning range')
    from loraframe import validate
    validate(getattr(c, 'LORA_NETID', 0), getattr(c, 'LORA_ADDR', 0))
    return tx, rx, sf, bw, cr
