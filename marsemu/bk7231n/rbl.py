"""The RT-Thread OTA package (``.rbl``) the FC41D's firmware is delivered in.

A 96-byte header, then the application image, gzip-compressed and AES-256-CBC
encrypted.  The key is the default of Beken's public SDK tools, documented
for years by the BK7231 community; Quectel's bootloader uses it unchanged.
Some packages (``QLSECFOTA``) carry a signature in front: its 127 bytes replace
the start of the package, which is moved to the end.
"""
from __future__ import annotations

import struct
import zlib
from dataclasses import dataclass

MAGIC = b"RBL\0"
SECURE_MAGIC = b"QLSECFOTA!!!"
SECURE_HEADER = 127
HEADER = struct.Struct("<4sII16s24s24sIIIII")
CRYPT_MASK, CRYPT_NONE, CRYPT_AES256 = 0xF, 0, 2
CMPRS_MASK, CMPRS_NONE, CMPRS_GZIP = 0xF00, 0, 0x100

#: Beken's default OTA key and IV
KEY = b"0123456789ABCDEF0123456789ABCDEF"
IV = b"0123456789ABCDEF"


class RblError(ValueError):
    pass


@dataclass
class Rbl:
    algo: int
    timestamp: int
    partition: str
    version: str
    serial: str
    #: the application image, unpacked
    image: bytes
    #: the package itself, without a signature wrapper
    package: bytes
    signed: bool = False


def is_rbl(data: bytes) -> bool:
    return data[:4] == MAGIC or data[:12] == SECURE_MAGIC


def fnv1a(data: bytes) -> int:
    h = 0x811C9DC5
    for b in data:
        h = ((h ^ b) * 0x01000193) & 0xFFFFFFFF
    return h


def _text(raw: bytes) -> str:
    return raw.split(b"\0")[0].decode("latin1")


def unpack(data: bytes, key: bytes = KEY, iv: bytes = IV) -> Rbl:
    signed = data[:12] == SECURE_MAGIC
    if signed:
        data = data[-SECURE_HEADER:] + data[SECURE_HEADER:-SECURE_HEADER]
    if data[:4] != MAGIC or len(data) < HEADER.size:
        raise RblError("not an RBL package")
    _m, algo, ts, name, ver, sn, crc, digest, raw, packed, hcrc = HEADER.unpack_from(data)
    if zlib.crc32(data[:HEADER.size - 4]) != hcrc:
        raise RblError("RBL header checksum mismatch")
    body = data[HEADER.size:HEADER.size + packed]
    if len(body) != packed or zlib.crc32(body) != crc:
        raise RblError("RBL package is truncated or damaged")
    if algo & CRYPT_MASK == CRYPT_AES256:
        from .aes import cbc_decrypt
        body = cbc_decrypt(key, iv, body)
    elif algo & CRYPT_MASK != CRYPT_NONE:
        raise RblError(f"RBL encryption {algo & CRYPT_MASK} is not supported")
    if algo & CMPRS_MASK == CMPRS_GZIP:
        try:
            body = zlib.decompressobj(31).decompress(body)
        except zlib.error as e:
            raise RblError(f"RBL package does not decompress (another key?): {e}") from None
    elif algo & CMPRS_MASK != CMPRS_NONE:
        raise RblError(f"RBL compression {(algo & CMPRS_MASK) >> 8} is not supported")
    body = body[:raw]
    if len(body) != raw or fnv1a(body) != digest:
        raise RblError("RBL contents do not match their hash")
    return Rbl(algo, ts, _text(name), _text(ver), _text(sn), body, data[:HEADER.size + packed], signed)
