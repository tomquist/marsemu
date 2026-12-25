"""AES in plain Python (tables), for the OTA container and the access point's
key exchange.  The FC41D emulation has no other use for a crypto library."""
from __future__ import annotations

import struct


def _tables():
    exp, lg = [0] * 512, [0] * 256
    x = 1
    for i in range(255):
        exp[i] = x
        lg[x] = i
        x ^= (x << 1) ^ (0x11B if x & 0x80 else 0)
        x &= 0xFF
    for i in range(255, 512):
        exp[i] = exp[i - 255]
    sbox = [0] * 256
    for i in range(256):
        q = exp[255 - lg[i]] if i else 0
        r = 0
        for k in range(5):
            r ^= (q << k | q >> (8 - k)) & 0xFF
        sbox[i] = r ^ 0x63
    inv = [0] * 256
    for i, s in enumerate(sbox):
        inv[s] = i

    def mul(a, b):
        return exp[lg[a] + lg[b]] if a and b else 0
    te, td = [[0] * 256 for _ in range(4)], [[0] * 256 for _ in range(4)]
    for i in range(256):
        s = sbox[i]
        e = mul(s, 2) << 24 | s << 16 | s << 8 | mul(s, 3)
        s = inv[i]
        d = mul(s, 14) << 24 | mul(s, 9) << 16 | mul(s, 13) << 8 | mul(s, 11)
        for k in range(4):
            te[k][i] = e
            td[k][i] = d
            e = e >> 8 | (e & 0xFF) << 24
            d = d >> 8 | (d & 0xFF) << 24
    return sbox, inv, te, td


SBOX, INV_SBOX, TE, TD = _tables()


class AES:
    def __init__(self, key: bytes):
        nk = len(key) // 4
        if len(key) not in (16, 24, 32):
            raise ValueError("AES key must be 16, 24 or 32 bytes")
        self.rounds = nk + 6
        w = list(struct.unpack(f">{nk}I", key))
        rcon = 1
        for i in range(nk, 4 * (self.rounds + 1)):
            t = w[-1]
            if i % nk == 0:
                t = (t << 8 | t >> 24) & 0xFFFFFFFF
                t = self._sub(t) ^ rcon << 24
                rcon = (rcon << 1) ^ (0x11B if rcon & 0x80 else 0)
            elif nk > 6 and i % nk == 4:
                t = self._sub(t)
            w.append(w[i - nk] ^ t)
        self._enc = w
        dec = []
        for r in range(self.rounds, -1, -1):
            for v in w[4 * r:4 * r + 4]:
                if 0 < r < self.rounds:
                    v = (TD[0][SBOX[v >> 24]] ^ TD[1][SBOX[v >> 16 & 0xFF]] ^ TD[2][SBOX[v >> 8 & 0xFF]]
                         ^ TD[3][SBOX[v & 0xFF]])
                dec.append(v)
        self._dec = dec

    @staticmethod
    def _sub(t):
        return SBOX[t >> 24] << 24 | SBOX[t >> 16 & 0xFF] << 16 | SBOX[t >> 8 & 0xFF] << 8 | SBOX[t & 0xFF]

    def _crypt(self, block, k, tab, box, step):
        t0, t1, t2, t3 = tab
        s = [v ^ k[i] for i, v in enumerate(struct.unpack(">4I", block))]
        a, b = step, 4 - step
        n = 4 * self.rounds
        for r in range(4, n, 4):
            s = [t0[s[i] >> 24] ^ t1[s[(i + a) & 3] >> 16 & 0xFF] ^ t2[s[(i + 2) & 3] >> 8 & 0xFF]
                 ^ t3[s[(i + b) & 3] & 0xFF] ^ k[r + i] for i in (0, 1, 2, 3)]
        return struct.pack(">4I", *[
            (box[s[i] >> 24] << 24 | box[s[(i + a) & 3] >> 16 & 0xFF] << 16 | box[s[(i + 2) & 3] >> 8 & 0xFF] << 8
             | box[s[(i + b) & 3] & 0xFF]) ^ k[n + i] for i in (0, 1, 2, 3)])

    def encrypt(self, block: bytes) -> bytes:
        return self._crypt(block, self._enc, TE, SBOX, 1)

    def decrypt(self, block: bytes) -> bytes:
        return self._crypt(block, self._dec, TD, INV_SBOX, 3)


def cbc_decrypt(key: bytes, iv: bytes, data: bytes) -> bytes:
    if len(data) % 16:
        raise ValueError("CBC data must be a multiple of 16 bytes")
    dec = AES(key).decrypt
    plain = b"".join([dec(data[i:i + 16]) for i in range(0, len(data), 16)])
    chain = iv + data[:-16]
    return (int.from_bytes(plain, "big") ^ int.from_bytes(chain, "big")).to_bytes(len(data), "big")


def key_wrap(kek: bytes, data: bytes) -> bytes:
    """RFC 3394, used for the group key in WPA2's handshake."""
    aes = AES(kek)
    a, r = b"\xA6" * 8, [data[i:i + 8] for i in range(0, len(data), 8)]
    for j in range(6):
        for i in range(len(r)):
            b = aes.encrypt(a + r[i])
            a = (int.from_bytes(b[:8], "big") ^ (len(r) * j + i + 1)).to_bytes(8, "big")
            r[i] = b[8:]
    return a + b"".join(r)
