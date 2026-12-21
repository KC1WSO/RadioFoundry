#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The RadioFoundry Authors
# RT-4D v0.01 (alpha) app-only wrapper, KC1WSO, 2026
"""Back up, install and read back the RT-4D v0.01 alpha on the matching K1 updater."""
from __future__ import annotations

import argparse
import hashlib
import struct
import sys
import time
import zlib
from pathlib import Path

import serial

APP_BASE = 0x08002800
APP_LIMIT = 0x0803E000
UPD_BASE = 0x0803E000
UPD_SIZE = 0x2000
PAGE = 0x800
CHUNK = 512
SYNC = b"\xA5\x5A"
KISS_AT32_UPDATE = b"\xC0\x0B" + b"AT32" + b"\xC0"
T_INFO = 0x01
T_ERASE = 0x02
T_WRITE = 0x03
T_READ = 0x04
T_FINISH = 0x05
T_REBOOT = 0x06


def frame(typ: int, payload: bytes = b"", reply: bool = False) -> bytes:
    body = bytes([typ | (0x80 if reply else 0)]) + struct.pack("<H", len(payload)) + payload
    crc = zlib.crc32(body) & 0xFFFFFFFF
    return SYNC + body + struct.pack("<I", crc)


class Updater:
    def __init__(self, port: str, baud: int = 115200, timeout: float = 1.0):
        self.ser = serial.Serial(port, baud, timeout=0.02, write_timeout=5, dsrdtr=False, rtscts=False)
        self.buf = bytearray()
        self.timeout = timeout

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass

    def _extract(self):
        while True:
            i = self.buf.find(SYNC)
            if i < 0:
                if len(self.buf) > 8192:
                    del self.buf[:-4096]
                return None
            if i:
                del self.buf[:i]
            if len(self.buf) < 9:
                return None
            typ = self.buf[2]
            ln = self.buf[3] | (self.buf[4] << 8)
            if ln > 520:
                del self.buf[:2]
                continue
            total = 5 + ln + 4
            if len(self.buf) < total:
                return None
            payload = bytes(self.buf[5:5 + ln])
            crc = struct.unpack_from("<I", self.buf, 5 + ln)[0]
            if (zlib.crc32(bytes(self.buf[2:5 + ln])) & 0xFFFFFFFF) != crc:
                del self.buf[:2]
                continue
            del self.buf[:total]
            return typ, payload

    def read_reply(self, typ: int, timeout: float | None = None, raw_len: int | None = None):
        deadline = time.monotonic() + (self.timeout if timeout is None else timeout)
        while time.monotonic() < deadline:
            got = self._extract()
            if got:
                rtyp, payload = got
                if rtyp == (typ | 0x80):
                    if raw_len is not None and len(payload) != raw_len:
                        raise RuntimeError(f"reply type {rtyp:#x}: length {len(payload)} want {raw_len}")
                    return payload
                # ignore stale frames
                continue
            chunk = self.ser.read(4096)
            if chunk:
                self.buf.extend(chunk)
        return None

    def transact(self, typ: int, payload: bytes = b"", tries: int = 3, timeout: float | None = None,
                 raw_len: int | None = None):
        for attempt in range(1, tries + 1):
            self.ser.write(frame(typ, payload))
            self.ser.flush()
            rep = self.read_reply(typ, timeout, raw_len)
            if rep is not None:
                return rep
            print(f"[k1] no reply to op {typ:#04x} (try {attempt}/{tries})", flush=True)
        raise TimeoutError(f"updater did not answer op {typ:#04x}")

    def enter(self):
        self.buf.clear()
        self.ser.reset_input_buffer()
        self.ser.write(KISS_AT32_UPDATE)
        self.ser.flush()
        # The app enters the updater from its host task and the updater waits 20 ms
        # before listening; INFO frames sent immediately are lost to the RX overrun.
        time.sleep(0.12)
        deadline = time.monotonic() + 4.0
        while time.monotonic() < deadline:
            try:
                rep = self.transact(T_INFO, b"", tries=1, timeout=0.25)
            except TimeoutError:
                rep = None
            if rep is not None and len(rep) == 24 and rep[:4] == b"RT4D":
                return decode_info(rep)
            time.sleep(0.05)
        raise RuntimeError("no RT4D updater response on K1 (diagnostic build flashed? radio on?)")

    def erase(self, length: int):
        rep = self.transact(T_ERASE, struct.pack("<I", length), tries=2, timeout=8.0, raw_len=1)
        if rep[0] != 0:
            raise RuntimeError(f"erase failed, status {rep[0]}")

    def write(self, addr: int, data: bytes):
        for attempt in range(1, 4):
            rep = self.transact(T_WRITE, struct.pack("<I", addr) + data, tries=1, timeout=2.0, raw_len=1)
            if rep[0] == 0:
                return
            if attempt == 3:
                raise RuntimeError(f"write {addr:#010x} failed, status {rep[0]}")

    def read(self, addr: int, length: int) -> bytes:
        if length <= 0 or length > CHUNK:
            raise ValueError("read length out of range")
        rep = self.transact(T_READ, struct.pack("<IH", addr, length), tries=3, timeout=2.0, raw_len=length)
        return rep

    def finish(self, addr: int, length: int, crc: int):
        rep = self.transact(T_FINISH, struct.pack("<III", addr, length, crc & 0xFFFFFFFF), tries=2,
                            timeout=5.0, raw_len=1)
        if rep[0] != 0:
            raise RuntimeError(f"verify failed, status {rep[0]}")

    def reboot(self):
        rep = self.transact(T_REBOOT, b"", tries=1, timeout=1.0, raw_len=1)
        if rep[0] != 0:
            raise RuntimeError(f"reboot refused, status {rep[0]}")


def decode_info(p: bytes) -> dict:
    magic = p[:4].decode("ascii", "replace")
    version = p[4]
    page = struct.unpack_from("<H", p, 6)[0]
    base, limit, ub, usz = struct.unpack_from("<IIII", p, 8)
    return {"magic": magic, "version": version, "page": page, "app_base": base,
            "app_limit": limit, "updater_base": ub, "updater_size": usz}


def read_flash(up: Updater, addr: int, length: int) -> bytes:
    out = bytearray()
    done = 0
    while done < length:
        n = min(CHUNK, length - done)
        out.extend(up.read(addr + done, n))
        done += n
        if done % (16 * 1024) == 0 or done == length:
            print(f"[k1] read {done}/{length}", flush=True)
    return bytes(out)


def write_app(up: Updater, image: bytes):
    if len(image) < 4:
        raise RuntimeError("image too small")
    sp, reset = struct.unpack_from("<II", image, 0)
    if not (0x20000000 <= sp <= 0x2000C000) or not (reset & 1) or not (APP_BASE <= (reset & ~1) < APP_LIMIT):
        raise RuntimeError(f"bad image vectors SP={sp:#x} reset={reset:#x}")
    app_len = APP_LIMIT - APP_BASE
    if len(image) < app_len:
        image = image + b"\x00" * (app_len - len(image))
    image = image[:app_len]
    crc = zlib.crc32(image) & 0xFFFFFFFF
    print(f"[k1] writing app {app_len} B, crc32={crc:#010x}", flush=True)
    up.erase(app_len)
    t0 = time.monotonic()
    chunks = (app_len + CHUNK - 1) // CHUNK
    for i in range(chunks):
        off = i * CHUNK
        block = image[off:off + CHUNK]
        up.write(APP_BASE + off, block)
        if i % 16 == 0 or i == chunks - 1:
            print(f"[k1] wrote {i + 1}/{chunks} chunks ({time.monotonic() - t0:.1f}s)", flush=True)
    up.finish(APP_BASE, app_len, crc)
    print("[k1] verify OK; rebooting", flush=True)
    up.reboot()


APP_SHA = "8e66b8e23d81c2b8dec4d87cfc4d8217f1322b218ce08effa4dc49a26c129325"
UPD_SHA = "1ad7faec20b2674f5aaa64e7269534e264716a74070c4874ee81e04670ab88d2"

def digest(data):
    return hashlib.sha256(data).hexdigest()

def connect(port):
    up = Updater(port, 9600)
    try:
        up.ser.write(b"\x55"*32)
        up.ser.flush()
        time.sleep(.08)
        up.ser.baudrate=115200
        info=up.enter()
        if info != dict(magic="RT4D", version=1, page=PAGE, app_base=APP_BASE,
                        app_limit=APP_LIMIT, updater_base=UPD_BASE, updater_size=UPD_SIZE):
            raise RuntimeError("Unsupported K1 layout")
        if digest(read_flash(up,UPD_BASE,UPD_SIZE)) != UPD_SHA:
            raise RuntimeError("Different resident updater. No further action.")
        return up
    except BaseException:
        up.close()
        raise

def main():
    app = Path(__file__).with_name("RT4D-v0.01-alpha-8e66b8e2-app.bin").read_bytes()
    if len(app)!=APP_LIMIT-APP_BASE or digest(app)!=APP_SHA:
        raise RuntimeError("Unexpected controller image")
    print("RT-4D v0.01 (alpha). Existing K1 installation only. Release PTT and maintain stable power.")
    port=input("RT-4D programming port (COM number or device path)? ").strip()
    if not port:
        return
    install=input("Type INSTALL for backup and update, or press Enter for backup only. ")=="INSTALL"
    up=connect(port)
    try:
        old=read_flash(up,APP_BASE,len(app))
        if len(old)!=len(app):
            raise RuntimeError("Incomplete backup")
        path=Path("RT4D-private-"+time.strftime("%Y%m%d-%H%M%S")+"-"+digest(old)[:12]+".bin")
        with path.open("xb") as f:
            f.write(old)
        if path.read_bytes()!=old:
            raise RuntimeError("Backup mismatch")
        print("Private application backup", path, digest(old))
        if old==app or not install:
            up.reboot()
            print("No write requested or already installed.")
            return
        write_app(up,app)
    finally:
        up.close()
    time.sleep(6)
    up=connect(port)
    try:
        if read_flash(up,APP_BASE,len(app))!=app:
            raise RuntimeError("Readback mismatch. Preserve backup and stop.")
        up.reboot()
        print("Verified full application and resident updater",APP_SHA)
    finally:
        up.close()

if __name__=="__main__":
    main()
