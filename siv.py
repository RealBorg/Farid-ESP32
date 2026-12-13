"""RFC 5297 AES-SIV using native AES. CMAC per RFC 4493 / NIST SP 800-38B.
No external nonce required. Independent associated-data strings supported.
"""


def xor(a, b):
    return bytes(x ^ y for x, y in zip(a, b))


def dbl(block):
    out = bytearray(16)
    carry = 0
    for i in range(15, -1, -1):
        x = block[i]
        out[i] = ((x << 1) & 255) | carry
        carry = x >> 7
    if carry:
        out[15] ^= 0x87
    return bytes(out)


def pad(data):
    return data + b'\x80' + b'\0' * (15 - len(data))


def equal(a, b):
    if len(a) != len(b):
        return False
    diff = 0
    for x, y in zip(a, b):
        diff |= x ^ y
    return diff == 0


def native_ecb(key):
    from cryptolib import aes
    return aes(key, 1).encrypt


def native_ctr(key, iv, data):
    from cryptolib import aes
    return aes(key, 6, iv).encrypt(data)


class CMAC:
    def __init__(self, encrypt):
        self.encrypt = encrypt
        self.k1 = dbl(encrypt(b'\0' * 16))
        self.k2 = dbl(self.k1)

    def digest(self, data):
        state = b'\0' * 16
        end = ((len(data)-1)//16)*16 if data else 0
        for i in range(0, end, 16):
            state = self.encrypt(xor(state, data[i:i+16]))
        last = data[end:]
        last = xor(last, self.k1) if len(last)==16 else xor(pad(last), self.k2)
        return self.encrypt(xor(state, last))


class SIV:
    def __init__(self, key, ecb=native_ecb, ctr=native_ctr):
        if len(key) not in (32,48,64):
            raise ValueError('invalid AES-SIV key length')
        half = len(key)//2
        self.mac = CMAC(ecb(key[:half]))
        self.key = key[half:]
        self.ctr = ctr

    def s2v(self, data, associated=()):
        d = self.mac.digest(b'\0'*16)
        for item in associated:
            d = xor(dbl(d), self.mac.digest(item))
        if len(data)>=16:
            t = data[:-16] + xor(data[-16:], d)
        else:
            t = xor(dbl(d), pad(data))
        return self.mac.digest(t)

    def crypt(self, tag, data):
        iv = bytearray(tag)
        iv[8] &= 0x7f
        iv[12] &= 0x7f
        return self.ctr(self.key, bytes(iv), data) if data else b''

    def seal(self, data, associated=()):
        tag = self.s2v(data, associated)
        return tag + self.crypt(tag, data)

    def open(self, packet, associated=()):
        if len(packet)<16:
            raise ValueError('short SIV packet')
        tag = packet[:16]
        data = self.crypt(tag, packet[16:])
        if not equal(tag, self.s2v(data, associated)):
            raise ValueError('authentication failed')
        return data
