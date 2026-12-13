"""Observed Waveshare stream framing; no address/network receive filtering."""
FRAME_TYPE = 0x11


def validate(netid, addr):
    if type(netid) is not int or not 0 <= netid <= 255:
        raise ValueError('NETID must be 0..255')
    if type(addr) is not int or not 0 <= addr <= 65535:
        raise ValueError('ADDR must be 0..65535')
    return netid, addr


def header(netid, addr):
    validate(netid, addr)
    return bytes((addr >> 8, addr & 255, netid, FRAME_TYPE))


def parse(raw):
    if len(raw) < 4 or raw[3] != FRAME_TYPE:
        return None
    return raw[2], (raw[0] << 8) | raw[1], raw[4:]


def display(text, netid, addr, default_netid, default_addr):
    prefix = []
    if netid is not None and netid != default_netid:
        prefix.append('N:%d' % netid)
    if addr is not None and addr != default_addr:
        prefix.append('A:%d' % addr)
    return ' '.join(prefix + [text])
