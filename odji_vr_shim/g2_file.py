# SPDX-License-Identifier: MIT
"""Clean-room helpers for the G2 blackbox DUSS file-transfer surface.

G2 ``dji_blackbox`` creates a generic DUSS file server and registers
``0x00/0x2A`` (``FILE_TRANS_OP_SEND_REQUEST``) on stock USB MI04.  This module
provides the request builder, a model of the stock path filter and response
classification for offline tests/bench diagnostics.  It performs no USB or
device I/O.

Rootless GFLY acquisition is *not* solved by this surface: on production
builds plaintext requests are restricted to a small allowlist that excludes
``/blackbox/gls_flyctrl/GFLY*.DAT``, while the encryption flag (``0x04``) passes
the broad ``/blackbox/`` filter but makes the sender return a LOGH/AES
encrypted snapshot rather than a live 200 Hz pose stream.
"""

from __future__ import annotations

import re
import struct
from dataclasses import dataclass

from .g2_vf import DumlFrame, encode_v1, iter_v1, parse_v1

PC_FILE_ADDR = 0x0A      # PC type 10/index 0 used by G3 file-transfer captures
PC_FILE_ADDR_VF = 0x2A   # Virtual Flight PC host fallback
BLACKBOX_ADDR = 0x5D     # blackbox/2 (0x1D02)
FILE_TRANS = (0x00, 0x2A)
OP_SEND_REQUEST = 0x08
EXT_TAG = 0x09
ENC_FLAG = 0x04

PLAINTEXT_ALLOWLIST = (
    re.compile(r"^/blackbox/flight_record/"),
    re.compile(r"^/blackbox/flyctrl/"),
    re.compile(r"^/blackbox/info/export_list\.json$"),
    re.compile(r"^/data/public/device_config\.json$"),
    re.compile(r"^/tmp/device\.crt$"),
    re.compile(r"^/blackbox/info/list\.json$"),
)
ENCRYPTED_ALLOW = re.compile(r"^/blackbox/")
ENCRYPTED_DENY = re.compile(r"^/blackbox/(upgrad(e$|e/.*$))")
TRAVERSAL = re.compile(r".*/\.\..*")


@dataclass(frozen=True)
class FileRequest:
    path: str
    flags: int | None


def build_file_request(
    path: str,
    *,
    flags: int | None = None,
    seq: int = 0,
    src: int = PC_FILE_ADDR,
    dst: int = BLACKBOX_ADDR,
    ack: int = 2,
) -> bytes:
    """Build a DUML v1 ``0x00/0x2A op 0x08`` send-request frame.

    ``flags=None`` sends no extension (plaintext request). With an integer
    ``flags`` the extension TLV ``09 01 <flags>`` is appended; bit ``0x04``
    requests encrypted LOGH export on production builds.
    """
    if not path.startswith("/") or "\x00" in path:
        raise ValueError("path must be an absolute ASCII path without NUL")
    try:
        raw_path = path.encode("ascii")
    except UnicodeEncodeError as exc:
        raise ValueError("path must be ASCII") from exc
    if not raw_path or len(raw_path) > 250:
        raise ValueError("path length must be 1..250 bytes")
    if flags is not None and not 0 <= flags <= 0xFF:
        raise ValueError("flags must be a byte (0..255)")
    payload = bytes((OP_SEND_REQUEST, len(raw_path))) + raw_path
    if flags is not None:
        payload += bytes((EXT_TAG, 0x01, flags))
    return encode_v1(src, dst, seq, FILE_TRANS, payload, ack=ack)


def parse_file_request(frame: DumlFrame) -> FileRequest:
    """Decode a ``0x00/0x2A`` send-request frame's path and optional flags."""
    if frame.cmd != FILE_TRANS:
        raise ValueError("not a file-transfer frame")
    payload = frame.payload
    if len(payload) < 2 or payload[0] != OP_SEND_REQUEST:
        raise ValueError("not a send-request payload")
    path_len = payload[1]
    if len(payload) < 2 + path_len:
        raise ValueError("truncated path")
    path = payload[2 : 2 + path_len].decode("ascii")
    rest = payload[2 + path_len :]
    flags: int | None = None
    if rest:
        if len(rest) != 3 or rest[0] != EXT_TAG or rest[1] != 0x01:
            raise ValueError("malformed extension TLV")
        flags = rest[2]
    return FileRequest(path=path, flags=flags)


def path_allowed(path: str, *, encrypted_flag: bool) -> bool:
    """Model the stock production path filter in G2 ``libduml_frwk``.

    With ``encrypted_flag=False`` only the six plaintext allowlist regexes
    match. With ``encrypted_flag=True`` the broad ``^/blackbox/`` filter is
    used, excluding the upgrade path and ``..`` traversal.
    """
    if TRAVERSAL.search(path):
        return False
    if encrypted_flag:
        return bool(ENCRYPTED_ALLOW.match(path)) and not bool(ENCRYPTED_DENY.match(path))
    return any(pattern.match(path) for pattern in PLAINTEXT_ALLOWLIST)


def looks_like_logh(data: bytes) -> bool:
    """True when exported bytes start with the production LOGH container."""
    return data.startswith(b"LOGH")


def looks_like_gfly(data: bytes) -> bool:
    """True when the first 512 bytes contain the GFLY ``DJI_LOG_V3;`` header."""
    return b"DJI_LOG_V3;" in data[:512]


def classify_export(data: bytes) -> str:
    """Classify a small response prefix for bench diagnostics."""
    if looks_like_logh(data):
        return "logh_encrypted"
    if looks_like_gfly(data):
        return "gfly_plaintext"
    if data[:1] in (b"{", b"["):
        return "json_plaintext"
    return "unknown"


def pc_ack_frame(seq: int, payload: bytes, *, src: int = PC_FILE_ADDR) -> bytes:
    """Build a PC->blackbox ack/response frame (attr 0x80) for file transfer.

    Payloads observed on G3 captures: open ``00 d0 03 a0 0f 01 01``, progress
    ``00 <u32le>`` and done ``00``. G2 uses normal DUSS mode rather than G3
    raw TRANS mode, so live framing still needs verification on a stock G2.
    """
    return encode_v1(src, BLACKBOX_ADDR, seq, FILE_TRANS, payload, ack=0, response=True)


def progress_ack(offset: int) -> bytes:
    return b"\x00" + struct.pack("<I", offset & 0xFFFFFFFF)


__all__ = [
    "BLACKBOX_ADDR",
    "ENC_FLAG",
    "EXT_TAG",
    "FILE_TRANS",
    "FileRequest",
    "OP_SEND_REQUEST",
    "PC_FILE_ADDR",
    "PC_FILE_ADDR_VF",
    "build_file_request",
    "classify_export",
    "iter_v1",
    "looks_like_gfly",
    "looks_like_logh",
    "parse_file_request",
    "parse_v1",
    "path_allowed",
    "pc_ack_frame",
    "progress_ack",
]
