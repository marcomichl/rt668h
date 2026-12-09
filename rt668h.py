#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# /// script
# requires-python = ">=3.8"
# dependencies = [
#   "pyserial>=3.5",
#   "PyYAML>=5.4",
# ]
# ///
"""
rt668h.py - cross-platform (Linux/Windows/macOS) programmer for the RT668H
analog radio, replacing the Windows-only "RT668H V1.4" software.

Serial interface (9600 baud, 8N1, DTR and RTS asserted). Block addresses in
the protocol are big-endian; frequencies and tone codes inside the EEPROM are
BCD stored least-significant byte first. The radio answers 0x06 (ACK) to
control commands.

  Hello      : 02 48 33 32 47 52 41 4D     (STX + "H32GRAM")  -> radio: 06
  Handshake  : send 02 -> radio answers 8 bytes (ignored)
               send 06 -> radio answers 1 byte
               send 05 -> radio answers 6 bytes (radio ID / password)
  Read block : send 06 -> radio: 06
               send 52 <addr_hi> <addr_lo> 08        ('R')
                 -> radio: 57 <addr_hi> <addr_lo> 08 <8 data bytes>
               ... repeated for every 8-byte block
  Write block: send 06 -> radio: 06
               send 57 <addr_hi> <addr_lo> 08 <8 data bytes>   ('W')
                 -> radio: 06 (ACK)
               ... repeated for every 8-byte block
  Finish     : send 62                                      ('b')

EEPROM map : 126 blocks x 8 bytes = 1008 bytes, addresses 0x000..0x3E8.
A block number n (5..130 as used by the Windows software) covers
address (n-5)*8.

.dat codeplug file (ASCII):
  line 1 : header, e.g. "[TC32_Analog_Redio]"
  lines 2..127 : "57 hi lo 08 d0 d1 d2 d3 d4 d5 d6 d7" (uppercase hex,
                 space separated, trailing space), i.e. exactly the write
                 command for that block.

Channel encoding (channel i, i = 0..15):
  freq block  @ 0x10 + 16*i : d3..d0 = RX frequency as decimal digits
                              (value = MHz * 100000), d7..d4 = TX frequency
  flags block @ 0x18 + 16*i : d1 d0 = RX CTC/DCS code, d3 d2 = TX CTC/DCS code,
                              d4 = flag bits, d5..d7 = spec/hopping code.
  Flag bits: b0 busy-lock(on=0), b1 (set by the vendor software, also on
             channels without DEC tone), b2 narrow, b3 power(high=1),
             b4 scan-add(no=1), b5 scramble(no=1), b6 compander(no=1),
             b7 spec-code(on=0).

Radio settings:
  0x3C0 : beep(b0), battery-save(b1), voice-ann(b2-3, 2=on), b4 reserved
          (forced to 1 on write), code-switch(b5), scan-mode(b6, 0=carrier
          1=time), b7 reserved
  0x3C1 : squelch 0-9            0x3C5 : spec mode 0=spec-code 1=encryption
  0x3C2 : side key 1 short code  0x3C6 : unused
  0x3C3 : TOT 0=off, 1-6=30-180s 0x3C7 : vox delay (n+1)*0.5 s
  0x3C4 : vox level 0=off, 1-9
  0x3C8 : side key 1 long code   0x3C9 : roger beep (b0)
  0x3CD : tx display channel (b0) 0x3B0 : R/W password (8 ASCII, FF pad)
  0x3D0 : radio ID string (e.g. "SMP558")

Usage:
  python3 rt668h.py ports                             list serial ports
  python3 rt668h.py show  file.dat
  python3 rt668h.py read  file.dat  [--port P]        read radio -> .dat
  python3 rt668h.py write file      [--port P]        program radio (.dat/.yaml)
  python3 rt668h.py export file.dat file.yaml         .dat -> editable YAML
  python3 rt668h.py build file.yaml file.dat          YAML -> .dat

The RT668H is a PMR446 radio. build/write accept any frequency, bandwidth
and power, but print a prominent warning for channels outside the PMR446
conditions (446.0-446.2 MHz, narrow, low power). Transmitting outside the
conditions of the radio's type approval is illegal in most countries - that
is the user's responsibility.
"""

import argparse
import json
import os
import sys
import time

try:
    import serial  # pyserial
    import serial.tools.list_ports
except ImportError:
    sys.stderr.write("Please install pyserial:  pip install pyserial\n")
    sys.exit(1)

# ----------------------------------------------------------------------
# constants of the protocol / memory layout
# ----------------------------------------------------------------------
HEADER = "[TC32_Analog_Redio]"      # default radio name header
FIRST_BLOCK = 5                     # software block index of address 0x000
LAST_BLOCK = 130                    # software block index of address 0x3E8
NBLOCKS = LAST_BLOCK - FIRST_BLOCK + 1   # 126 blocks
BLOCK_LEN = 8
EEPROM_SIZE = NBLOCKS * BLOCK_LEN   # 1008 bytes
N_CHANNELS = 16                     # channel count of the RT668H

CMD_HELLO = bytes([0x02, 0x48, 0x33, 0x32, 0x47, 0x52, 0x41, 0x4D])
CMD_ACK = 0x06
CMD_READ = 0x52                     # 'R'
CMD_WRITE = 0x57                    # 'W'
CMD_END = 0x62                      # 'b'

PMR446_MIN = 446.0                  # MHz, PMR446 band edges
PMR446_MAX = 446.2

# settings bytes/addresses (row 125 -> block 0x3C0, row 126 -> block 0x3C8;
# col 4..11 of a row = data bytes d0..d7 at block_addr + 0..7)
A_FLAGS = 0x3C0                     # write forces bit 4
A_SQUELCH = 0x3C1
A_SIDEKEY1S = 0x3C2
A_TOT = 0x3C3
A_VOXLEVEL = 0x3C4
A_SPECMODE = 0x3C5
A_VOXDELAY = 0x3C7
A_SIDEKEY1L = 0x3C8
A_ROGER = 0x3C9
A_TXDISPCH = 0x3CD
A_PASSWORD = 0x3B0                  # row 123, cols 4-11

# side key function lists (short stores combo index+1, long the raw index)
SIDEKEY_SHORT = ["OFF", "Scan", "Vox", "Channel lock"]
SIDEKEY_LONG = ["OFF", "Monitor Momentary", "Scan", "Vox", "Channel lock"]


class CodeplugError(ValueError):
    """invalid codeplug file or configuration value"""


class RadioError(IOError):
    """unexpected answer from the radio"""


# ----------------------------------------------------------------------
# factory default template, used as base for build
# (identical to RT668H_Codeplug_20240513.dat)
# ----------------------------------------------------------------------
FACTORY_TEMPLATE = """\
[TC32_Analog_Redio]
57 00 00 08 FF FF FF FF FF FF FF FF
57 00 08 08 FF FF FF FF 02 FF FF FF
57 00 10 08 25 06 60 44 25 06 60 44 
57 00 18 08 48 11 48 11 E7 25 51 43 
57 00 20 08 75 18 60 44 75 18 60 44 
57 00 28 08 48 11 48 11 E7 25 01 40 
57 00 30 08 25 31 60 44 25 31 60 44 
57 00 38 08 48 11 48 11 E7 25 91 46 
57 00 40 08 75 43 60 44 75 43 60 44 
57 00 48 08 48 11 48 11 E7 25 01 40 
57 00 50 08 25 56 60 44 25 56 60 44 
57 00 58 08 48 11 48 11 E7 25 51 43 
57 00 60 08 75 68 60 44 75 68 60 44 
57 00 68 08 48 11 48 11 E7 25 91 46 
57 00 70 08 25 81 60 44 25 81 60 44 
57 00 78 08 48 11 48 11 E7 25 61 44 
57 00 80 08 75 93 60 44 75 93 60 44 
57 00 88 08 48 11 48 11 E7 25 68 44 
57 00 90 08 25 06 61 44 25 06 61 44 
57 00 98 08 26 80 26 80 E7 25 02 42 
57 00 A0 08 75 18 61 44 75 18 61 44 
57 00 A8 08 26 80 26 80 E7 25 02 43 
57 00 B0 08 25 31 61 44 25 31 61 44 
57 00 B8 08 26 80 26 80 E7 25 02 44 
57 00 C0 08 75 43 61 44 75 43 61 44 
57 00 C8 08 26 80 26 80 E7 25 02 45 
57 00 D0 08 25 56 61 44 25 56 61 44 
57 00 D8 08 26 80 26 80 E7 25 02 46 
57 00 E0 08 75 68 61 44 75 68 61 44 
57 00 E8 08 26 80 26 80 E7 25 65 44 
57 00 F0 08 25 81 61 44 25 81 61 44 
57 00 F8 08 26 80 26 80 E7 25 62 44 
57 01 00 08 75 93 61 44 75 93 61 44 
57 01 08 08 26 80 26 80 E7 25 68 44 
57 01 10 08 FF FF FF FF FF FF FF FF 
57 01 18 08 FF FF FF FF FF FF FF FF 
57 01 20 08 FF FF FF FF FF FF FF FF 
57 01 28 08 FF FF FF FF FF FF FF FF 
57 01 30 08 FF FF FF FF FF FF FF FF 
57 01 38 08 FF FF FF FF FF FF FF FF 
57 01 40 08 FF FF FF FF FF FF FF FF 
57 01 48 08 FF FF FF FF FF FF FF FF 
57 01 50 08 FF FF FF FF FF FF FF FF 
57 01 58 08 FF FF FF FF FF FF FF FF 
57 01 60 08 FF FF FF FF FF FF FF FF 
57 01 68 08 FF FF FF FF FF FF FF FF 
57 01 70 08 FF FF FF FF FF FF FF FF 
57 01 78 08 FF FF FF FF FF FF FF FF 
57 01 80 08 FF FF FF FF FF FF FF FF 
57 01 88 08 FF FF FF FF FF FF FF FF 
57 01 90 08 FF FF FF FF FF FF FF FF 
57 01 98 08 FF FF FF FF FF FF FF FF 
57 01 A0 08 FF FF FF FF FF FF FF FF 
57 01 A8 08 FF FF FF FF FF FF FF FF 
57 01 B0 08 FF FF FF FF FF FF FF FF 
57 01 B8 08 FF FF FF FF FF FF FF FF 
57 01 C0 08 FF FF FF FF FF FF FF FF 
57 01 C8 08 FF FF FF FF FF FF FF FF 
57 01 D0 08 FF FF FF FF FF FF FF FF 
57 01 D8 08 FF FF FF FF FF FF FF FF 
57 01 E0 08 FF FF FF FF FF FF FF FF 
57 01 E8 08 FF FF FF FF FF FF FF FF 
57 01 F0 08 FF FF FF FF FF FF FF FF 
57 01 F8 08 FF FF FF FF FF FF FF FF 
57 02 00 08 FF FF FF FF FF FF FF FF 
57 02 08 08 FF FF FF FF FF FF FF FF 
57 02 10 08 FF FF FF FF FF FF FF FF 
57 02 18 08 FF FF FF FF FF FF FF FF 
57 02 20 08 FF FF FF FF FF FF FF FF 
57 02 28 08 FF FF FF FF FF FF FF FF 
57 02 30 08 FF FF FF FF FF FF FF FF 
57 02 38 08 FF FF FF FF FF FF FF FF 
57 02 40 08 FF FF FF FF FF FF FF FF 
57 02 48 08 FF FF FF FF FF FF FF FF 
57 02 50 08 FF FF FF FF FF FF FF FF 
57 02 58 08 FF FF FF FF FF FF FF FF 
57 02 60 08 FF FF FF FF FF FF FF FF 
57 02 68 08 FF FF FF FF FF FF FF FF 
57 02 70 08 FF FF FF FF FF FF FF FF 
57 02 78 08 FF FF FF FF FF FF FF FF 
57 02 80 08 FF FF FF FF FF FF FF FF 
57 02 88 08 FF FF FF FF FF FF FF FF 
57 02 90 08 FF FF FF FF FF FF FF FF 
57 02 98 08 FF FF FF FF FF FF FF FF 
57 02 A0 08 FF FF FF FF FF FF FF FF 
57 02 A8 08 FF FF FF FF FF FF FF FF 
57 02 B0 08 FF FF FF FF FF FF FF FF 
57 02 B8 08 FF FF FF FF FF FF FF FF 
57 02 C0 08 FF FF FF FF FF FF FF FF 
57 02 C8 08 FF FF FF FF FF FF FF FF 
57 02 D0 08 FF FF FF FF FF FF FF FF 
57 02 D8 08 FF FF FF FF FF FF FF FF 
57 02 E0 08 FF FF FF FF FF FF FF FF 
57 02 E8 08 FF FF FF FF FF FF FF FF 
57 02 F0 08 FF FF FF FF FF FF FF FF 
57 02 F8 08 FF FF FF FF FF FF FF FF 
57 03 00 08 FF FF FF FF FF FF FF FF 
57 03 08 08 FF FF FF FF FF FF FF FF 
57 03 10 08 FF FF FF FF FF FF FF FF 
57 03 18 08 FF FF FF FF FF FF FF FF 
57 03 20 08 FF FF FF FF FF FF FF FF 
57 03 28 08 FF FF FF FF FF FF FF FF 
57 03 30 08 FF FF FF FF FF FF FF FF 
57 03 38 08 FF FF FF FF FF FF FF FF 
57 03 40 08 FF FF FF FF FF FF FF FF 
57 03 48 08 FF FF FF FF FF FF FF FF 
57 03 50 08 FF FF FF FF FF FF FF FF 
57 03 58 08 FF FF FF FF FF FF FF FF 
57 03 60 08 FF FF FF FF FF FF FF FF 
57 03 68 08 FF FF FF FF FF FF FF FF 
57 03 70 08 FF FF FF FF FF FF FF FF 
57 03 78 08 FF FF FF FF FF FF FF FF 
57 03 80 08 FF FF FF FF FF FF FF FF 
57 03 88 08 FF FF FF FF FF FF FF FF 
57 03 90 08 FF FF FF FF FF FF FF FF 
57 03 98 08 FF FF FF FF FF FF FF FF 
57 03 A0 08 FF FF FF FF FF FF FF FF 
57 03 A8 08 FF FF FF FF FF FF FF FF 
57 03 B0 08 FF FF FF FF FF FF FF FF 
57 03 B8 08 FF FF FF FF FF FF FF FF 
57 03 C0 08 9B 03 04 06 05 00 00 00
57 03 C8 08 03 06 00 00 00 00 00 00
57 03 D0 08 53 4D 50 35 35 38 FF FF 
57 03 D8 08 FF FF FF FF FF FF FF FF 
57 03 E0 08 FF FF FF FF FF FF FF FF 
57 03 E8 08 FF FF FF FF FF FF FF FF 
"""


# ----------------------------------------------------------------------
# low level protocol helpers
# ----------------------------------------------------------------------
class Radio:
    def __init__(self, port, baud=9600, timeout=3.0):
        self.ser = serial.Serial(port=port, baudrate=baud, bytesize=8,
                                 parity=serial.PARITY_NONE,
                                 stopbits=1, timeout=timeout)
        self.ser.dtr = True                 # radio expects DTR/RTS asserted
        self.ser.rts = True
        self.timeout = timeout

    def close(self):
        self.ser.close()

    def _flush(self):
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()

    def _send(self, data):
        self.ser.write(data)
        self.ser.flush()

    def _recv(self, n, timeout=None):
        """Read exactly n bytes or raise TimeoutError."""
        if timeout is not None:
            self.ser.timeout = timeout
        try:
            buf = self.ser.read(n)
        finally:
            self.ser.timeout = self.timeout
        if len(buf) != n:
            raise TimeoutError("expected %d bytes, got %d" % (n, len(buf)))
        return buf

    def connect(self, retries=3):
        """STX + 'H32GRAM' hello. Radio answers a single ACK."""
        for _ in range(retries):
            self._flush()
            self._send(CMD_HELLO)
            try:
                reply = self._recv(1)
            except TimeoutError:
                continue
            if reply[0] == CMD_ACK:
                return True
        raise TimeoutError("radio did not answer the hello (is it switched "
                           "on, is the plug fully inserted, right port?)")

    def handshake(self):
        """Handshake sequence after the hello."""
        self._flush()
        self._send(bytes([0x02]))
        self._recv(8)                       # 8 bytes, contents ignored
        self._send(bytes([0x06]))
        self._recv(1)
        self._send(bytes([0x05]))
        ident = self._recv(6)               # radio ID / password
        return ident

    def read_block(self, addr):
        self._send(bytes([CMD_READ, (addr >> 8) & 0xFF, addr & 0xFF, BLOCK_LEN]))
        resp = self._recv(4 + BLOCK_LEN)
        if resp[0] != CMD_WRITE or resp[3] != BLOCK_LEN:
            raise RadioError("bad read response at 0x%03X: %s" % (addr, resp.hex()))
        return resp[4:]

    def write_block(self, addr, data):
        assert len(data) == BLOCK_LEN
        self._send(bytes([CMD_WRITE, (addr >> 8) & 0xFF, addr & 0xFF,
                          BLOCK_LEN]) + data)
        reply = self._recv(1)
        if reply[0] != CMD_ACK:
            raise RadioError("no ACK writing block 0x%03X (got 0x%02X)"
                          % (addr, reply[0]))

    def end(self):
        self._flush()
        self._send(bytes([CMD_END]))


def _expect_ack(radio):
    reply = radio._recv(1)
    if reply[0] != CMD_ACK:
        raise RadioError("expected ACK, got 0x%02X" % reply[0])


def read_radio(port):
    """Read the full EEPROM. Returns (ident, 1008 bytes)."""
    radio = Radio(port)
    try:
        radio.connect()
        ident = radio.handshake()
        radio._send(bytes([CMD_ACK]))
        _expect_ack(radio)
        image = bytearray()
        for addr in range(0, EEPROM_SIZE, BLOCK_LEN):
            image += radio.read_block(addr)
        radio.end()
    finally:
        radio.close()
    return ident, bytes(image)


def prepare_write_image(image):
    """the image as it will end up in the radio"""
    if len(image) != EEPROM_SIZE:
        raise ValueError("image must be %d bytes" % EEPROM_SIZE)
    data = bytearray(image)
    # the radio's settings flag byte gets bit 4 forced on every write:
    data[0x3C0] = (data[0x3C0] & 0xEF) | 0x10
    return bytes(data)


def write_radio(port, image):
    """Write a full 1008 byte EEPROM image."""
    data = prepare_write_image(image)
    radio = Radio(port)
    try:
        radio.connect()
        radio.handshake()
        radio._send(bytes([CMD_ACK]))
        _expect_ack(radio)
        for addr in range(0, EEPROM_SIZE, BLOCK_LEN):
            radio.write_block(addr, data[addr:addr + BLOCK_LEN])
        radio.end()
    finally:
        radio.close()


def radio_id(image):
    """radio ID string at 0x3D0 (e.g. 'SMP558')"""
    return image[0x3D0:0x3D8].split(b"\xFF")[0].decode("ascii", "replace")


def list_ports():
    """serial ports, most likely programming cable first"""
    ports = list(serial.tools.list_ports.comports())
    if sys.platform == "darwin":            # /dev/cu.* is right on macOS
        for p in ports:
            if p.device.startswith("/dev/tty."):
                p.device = "/dev/cu." + p.device[len("/dev/tty."):]

    def score(p):
        text = " ".join(str(x) for x in (p.device, p.description,
                                          p.manufacturer, p.hwid)).lower()
        if any(k in text for k in ("prolific", "2303", "usbserial",
                                   "ch340", "ftdi", "cp210")):
            return 0
        if "bluetooth" in text or "debug-console" in text:
            return 2
        return 1
    return sorted(ports, key=score)


def auto_port():
    ports = [p for p in list_ports() if "bluetooth" not in p.device.lower()
             and "debug-console" not in p.device.lower()]
    if len(ports) == 1:
        return ports[0].device
    if not ports:
        raise SystemExit("no serial port found - is the cable plugged in "
                         "and its driver installed?  (see: rt668h.py ports)")
    raise SystemExit("several serial ports found, choose one with --port:\n  "
                     + "\n  ".join(p.device for p in ports))


# ----------------------------------------------------------------------
# .dat codeplug file format
# ----------------------------------------------------------------------
def save_dat(path, image, header=HEADER):
    lines = [header]
    for addr in range(0, EEPROM_SIZE, BLOCK_LEN):
        blk = image[addr:addr + BLOCK_LEN]
        lines.append("57 %02X %02X 08 %s " % (
            (addr >> 8) & 0xFF, addr & 0xFF,
            " ".join("%02X" % b for b in blk)))
    # preserve the line-ending style of an existing file (CRLF is what the
    # the reference Windows software writes; some files use plain LF)
    newline = "\r\n"
    try:
        with open(path, "rb") as f:
            if b"\r\n" not in f.read(200):
                newline = "\n"
    except FileNotFoundError:
        pass
    with open(path, "w", newline=newline) as f:
        f.write("\n".join(lines) + "\n")


def load_dat(path):
    """Returns (header, 1008-byte image)."""
    with open(path, "r", encoding="ascii", errors="replace") as f:
        lines = f.read().splitlines()
    return parse_dat_lines(lines, path)


def factory_template():
    return parse_dat_lines(FACTORY_TEMPLATE.splitlines(), "factory template")[1]


def parse_dat_lines(lines, name="codeplug"):
    """Strict parser: every one of the 126 blocks must be present exactly
    once, as '57 hi lo 08 d0..d7'. Returns (header, image)."""
    if not lines or not lines[0].strip().startswith("["):
        raise CodeplugError("%s: first line must be a header like %s"
                            % (name, HEADER))
    header = lines[0].strip()
    image = bytearray(b"\xFF" * EEPROM_SIZE)
    seen = set()
    for lineno, line in enumerate(lines[1:], start=2):
        line = line.strip()
        if not line:
            continue
        try:
            vals = [int(p, 16) for p in line.split()]
        except ValueError:
            raise CodeplugError("%s line %d: not hex: %r" % (name, lineno, line))
        if len(vals) != 4 + BLOCK_LEN or any(v > 0xFF for v in vals):
            raise CodeplugError("%s line %d: expected 12 bytes: %r"
                                % (name, lineno, line))
        if vals[0] != CMD_WRITE or vals[3] != BLOCK_LEN:
            raise CodeplugError("%s line %d: not a write record: %r"
                                % (name, lineno, line))
        addr = (vals[1] << 8) | vals[2]
        if addr % BLOCK_LEN or addr >= EEPROM_SIZE:
            raise CodeplugError("%s line %d: bad address 0x%03X"
                                % (name, lineno, addr))
        if addr in seen:
            raise CodeplugError("%s line %d: duplicate address 0x%03X"
                                % (name, lineno, addr))
        seen.add(addr)
        image[addr:addr + BLOCK_LEN] = bytes(vals[4:])
    missing = [a for a in range(0, EEPROM_SIZE, BLOCK_LEN) if a not in seen]
    if missing:
        raise CodeplugError("%s: %d of %d blocks missing (first: 0x%03X)"
                            % (name, len(missing), NBLOCKS, missing[0]))
    return header, bytes(image)


def _hexbytes(val, n, what):
    """'25 51 43' -> exactly n bytes, else CodeplugError"""
    try:
        b = bytes.fromhex(str(val).replace(" ", ""))
    except ValueError:
        raise CodeplugError("%s: not hex: %r" % (what, val))
    if len(b) != n:
        raise CodeplugError("%s: needs exactly %d bytes, got %d (%r)"
                            % (what, n, len(b), val))
    return b


# ----------------------------------------------------------------------
# codeplug <-> config (YAML) model
# ----------------------------------------------------------------------
def _truthy(v, default=False):
    if v is None:
        return default
    if isinstance(v, bool):
        return v
    if isinstance(v, str):
        return v.strip().lower() in ("on", "yes", "true", "1")
    return bool(v)


def _tone_in(v):
    """normalize a tone spec: 'off' | float Hz | 'D026N' | '114.8'"""
    if v is None or v is False:            # YAML: off / no / false
        return "off"
    if v is True:                          # YAML: on / yes / true
        raise CodeplugError("tone 'on' is ambiguous - give a CTCSS frequency "
                            "like \"114.8\" or a DCS code like \"D023N\"")
    if isinstance(v, (int, float)):
        return float(v)
    s = str(v).strip()
    if s.lower() in ("off", "none", ""):
        return "off"
    if s[:1] in ("D", "d"):
        return s.upper()
    try:
        return float(s.replace("Hz", "").strip())
    except ValueError:
        raise CodeplugError("bad tone: %r" % v)


def freq_from_bytes(d0, d1, d2, d3):
    """4 bytes -> MHz (decimal digits, value = MHz * 100000). None if FF."""
    if (d0, d1, d2, d3) == (0xFF, 0xFF, 0xFF, 0xFF):
        return None
    digits = "%02X%02X%02X%02X" % (d3, d2, d1, d0)
    try:
        return int(digits) / 100000.0
    except ValueError:
        return None


def enc_freq(mhz):
    """MHz -> 4 bytes (None -> FF FF FF FF)."""
    if mhz is None:
        return bytes([0xFF] * 4)
    if isinstance(mhz, bool):
        raise CodeplugError("bad frequency: %r" % mhz)
    try:
        val = int(round(float(mhz) * 100000))
    except (TypeError, ValueError):
        raise CodeplugError("bad frequency: %r" % mhz)
    if not 0 <= val <= 99999999:
        raise CodeplugError("frequency out of range: %s" % mhz)
    digits = "%08d" % val
    return bytes(int(digits[k:k + 2], 16) for k in (6, 4, 2, 0))


def ctcdcs_from_bytes(d_hi, d_lo):
    """2 bytes -> '114.8 Hz' | 'D026N' | 'D026I' | 'OFF'."""
    if d_hi == 0xFF and d_lo == 0xFF:
        return "OFF"
    s = "%02X%02X" % (d_hi, d_lo)
    if s[0] == "8":
        return "D%sN" % s[1:]
    if s[0] == "C":
        return "D%sI" % s[1:]
    if s.isdigit():
        return "%.1f Hz" % (int(s) / 10.0)
    return s


def enc_tone(v):
    """'off' | Hz | 'D026N' -> 2 bytes."""
    v = _tone_in(v)
    if v == "off":
        return bytes([0xFF, 0xFF])
    if isinstance(v, float):
        if not 60.0 <= v <= 260.0:
            raise CodeplugError("bad CTCSS tone: %s Hz" % v)
        digits = "%04d" % int(round(v * 10))
        return bytes([int(digits[0:2], 16), int(digits[2:4], 16)])
    # DCS: D026N / D026I (octal code)
    if len(v) == 5 and v[0] == "D" and v[4] in "NI" and \
            all(c in "01234567" for c in v[1:4]):
        code = v[1:4]
        hi = int(("C" if v[4] == "I" else "8") + code[0], 16)
        lo = int(code[1:3], 16)
        return bytes([hi, lo])
    raise CodeplugError("bad tone: %s (use e.g. 114.8, D023N, D023I, off)" % v)


def channel_from_image(image, i):
    fb = 0x10 + 16 * i                 # frequency block
    fl = fb + 8                        # flag block
    flags = image[fl + 4]
    # the tone bytes are authoritative; flag bit 1 is set by the vendor
    # software on all channels, with or without a DEC tone
    dec = ctcdcs_from_bytes(image[fl + 1], image[fl])
    return {
        "ch": i + 1,
        "rx": freq_from_bytes(*image[fb:fb + 4]),
        "tx": freq_from_bytes(*image[fb + 4:fb + 8]),
        "dec": dec,
        "enc": ctcdcs_from_bytes(image[fl + 3], image[fl + 2]),
        "power": "high" if flags & 0x08 else "low",
        "width": "narrow" if flags & 0x04 else "wide",
        "scan_add": "no" if flags & 0x10 else "yes",
        "busy_lock": "off" if flags & 0x01 else "on",
        "scramble": "no" if flags & 0x20 else "yes",
        "compander": "no" if flags & 0x40 else "yes",
        "spec_code": "off" if flags & 0x80 else "on",
        "spec_raw": image[fl + 5:fl + 8].hex(" "),   # hopping code (d5-d7)
    }


def channel_to_image(ch, image):
    try:
        i = int(ch.get("ch", 0)) - 1
    except (TypeError, ValueError):
        raise CodeplugError("bad channel number: %r" % ch.get("ch"))
    if not 0 <= i < N_CHANNELS:
        raise CodeplugError("channel number out of range: %s" % ch.get("ch"))
    width = str(ch.get("width", "narrow")).lower()
    power = str(ch.get("power", "low")).lower()
    if width not in ("wide", "narrow"):
        raise CodeplugError("channel %d: width must be wide or narrow" % (i + 1))
    if power not in ("low", "high"):
        raise CodeplugError("channel %d: power must be low or high" % (i + 1))
    fb = 0x10 + 16 * i
    fl = fb + 8
    rx = ch.get("rx")
    tx = ch.get("tx", rx)
    image[fb:fb + 4] = enc_freq(rx)
    image[fb + 4:fb + 8] = enc_freq(tx)
    dec = enc_tone(ch.get("dec", "off"))          # stored little-endian
    enc = enc_tone(ch.get("enc", "off"))
    image[fl], image[fl + 1] = dec[1], dec[0]
    image[fl + 2], image[fl + 3] = enc[1], enc[0]
    if dec != b'\xFF\xFF':                        # a tone enables DEC
        flags = image[fl + 4] | 0x02
    else:                                         # keep base enable bit
        flags = image[fl + 4]
    image[fl + 4] = flags
    flags = image[fl + 4]
    if _truthy(ch.get("busy_lock")):          # ON  = bit clear
        flags &= ~0x01
    else:
        flags |= 0x01
    flags = (flags | 0x04) if width == "narrow" else (flags & ~0x04)
    flags = (flags | 0x08) if power == "high" else (flags & ~0x08)
    flags = (flags & ~0x10) if _truthy(ch.get("scan_add")) else (flags | 0x10)
    flags = (flags & ~0x20) if _truthy(ch.get("scramble")) else (flags | 0x20)
    flags = (flags & ~0x40) if _truthy(ch.get("compander")) else (flags | 0x40)
    flags = (flags & ~0x80) if _truthy(ch.get("spec_code")) else (flags | 0x80)
    image[fl + 4] = flags
    if "spec_raw" in ch:                      # preserve hopping code bytes
        image[fl + 5:fl + 8] = _hexbytes(ch["spec_raw"], 3,
                                         "channel %d spec_raw" % (i + 1))


def settings_from_image(image):
    d = image[0x3C0:0x3C8]             # row 125, data bytes d0..d7
    e = image[0x3C8:0x3D0]             # row 126, data bytes d0..d7
    pwd = image[A_PASSWORD:A_PASSWORD + 8]
    pwd = pwd.split(b"\xFF")[0].decode("ascii", "replace")
    return {
        "beep": bool(d[0] & 0x01),
        "battery_save": bool(d[0] & 0x02),
        "voice_ann": (d[0] & 0x0C) == 0x08,
        "scan_mode": "time" if d[0] & 0x40 else "carrier",
        "code_switch": bool(d[0] & 0x20),
        "squelch": d[1],
        # short key stores combo index + 1 (2..4); anything else is kept raw
        "side_key1_short": "OFF" if d[2] == 0 else
        (SIDEKEY_SHORT[d[2] - 1] if 2 <= d[2] <= len(SIDEKEY_SHORT) else d[2]),
        "reserved_flag_bits": d[0] & 0x90,
        "tot": d[3] * 30,
        "vox_level": d[4],
        "spec_mode": "encryption" if d[5] else "spec_code",
        "vox_delay": round((d[7] + 1) * 0.5, 1),
        "side_key1_long": SIDEKEY_LONG[e[0]] if e[0] < len(SIDEKEY_LONG) else e[0],
        "roger_beep": bool(e[1] & 0x01),
        "tx_display_ch": bool(e[5] & 0x01),
        "password": pwd,
    }


def _sidekey_val(v, table, short=False):
    """accept a friendly name or a raw code; returns the stored byte"""
    if v is None:
        return None
    if v is False:                          # YAML: off
        return 0
    if isinstance(v, str) and not v.isdigit():
        norm = v.replace("_", " ").strip().lower()
        for i, name in enumerate(table):
            if name.lower() == norm:
                return (i + 1 if i else 0) if short else i
        raise CodeplugError("unknown side key function: %s (valid: %s)"
                            % (v, " | ".join(table)))
    n = int(v)
    if n == 0:
        return 0
    if short:
        if not 2 <= n <= len(table):
            raise CodeplugError("side key code out of range: %d" % n)
        return n
    if not 1 <= n <= len(table) - 1:
        raise CodeplugError("side key code out of range: %d" % n)
    return n


def _int_range(v, lo, hi, what):
    if isinstance(v, bool):
        v = 0 if v is False else None
    try:
        n = int(v)
    except (TypeError, ValueError):
        raise CodeplugError("%s: not a number: %r" % (what, v))
    if not lo <= n <= hi:
        raise CodeplugError("%s must be %d..%d, got %d" % (what, lo, hi, n))
    return n


def settings_to_image(st, image):
    d0 = image[0x3C0]                  # keep reserved bits 4/7 from base
    d0 = (d0 & ~0x03) | (0x01 if _truthy(st.get("beep")) else 0) \
        | (0x02 if _truthy(st.get("battery_save")) else 0)
    d0 = ((d0 & ~0x0C) | 0x08) if _truthy(st.get("voice_ann")) else (d0 & ~0x0C)
    d0 = (d0 | 0x20) if _truthy(st.get("code_switch")) else (d0 & ~0x20)
    d0 = (d0 | 0x40) if str(st.get("scan_mode", "carrier")).lower() == "time" \
        else (d0 & ~0x40)
    image[0x3C0] = d0
    if st.get("reserved_flag_bits") is not None:   # keep radio's reserved bits
        d0 = (d0 & ~0x90) | (int(st["reserved_flag_bits"]) & 0x90)
        image[0x3C0] = d0
    image[A_SQUELCH] = _int_range(st.get("squelch", image[A_SQUELCH]),
                                  0, 9, "squelch")
    sks = _sidekey_val(st.get("side_key1_short", image[A_SIDEKEY1S]),
                       SIDEKEY_SHORT, short=True)
    image[A_SIDEKEY1S] = sks & 0xFF
    tot = st.get("tot", None)
    if tot is not None:
        tot = 0 if str(tot).lower() in ("off", "false", "none") \
            else _int_range(tot, 0, 180, "tot")
        if tot % 30:
            raise CodeplugError("TOT must be a multiple of 30 s (or off/0)")
        image[A_TOT] = tot // 30
    vox = st.get("vox_level", None)
    if vox is not None:
        image[A_VOXLEVEL] = 0 if str(vox).lower() in ("off", "false") \
            else _int_range(vox, 0, 9, "vox_level")
    sm = st.get("spec_mode", None)
    if sm is not None:
        if str(sm).lower() not in ("encryption", "spec_code"):
            raise CodeplugError("spec_mode must be spec_code or encryption")
        image[A_SPECMODE] = 1 if str(sm).lower() == "encryption" else 0
    vd = st.get("vox_delay", None)
    if vd is not None:
        try:
            n = int(round(float(vd) / 0.5)) - 1
        except (TypeError, ValueError):
            raise CodeplugError("vox_delay: not a number: %r" % vd)
        if not 0 <= n <= 5:
            raise CodeplugError("vox delay must be 0.5 .. 3.0 s")
        image[A_VOXDELAY] = n
    skl = _sidekey_val(st.get("side_key1_long", image[A_SIDEKEY1L]),
                       SIDEKEY_LONG)
    image[A_SIDEKEY1L] = skl & 0xFF
    e1 = image[A_ROGER]
    image[A_ROGER] = (e1 | 0x01) if _truthy(st.get("roger_beep")) else (e1 & ~0x01)
    e5 = image[A_TXDISPCH]
    image[A_TXDISPCH] = (e5 | 0x01) if _truthy(st.get("tx_display_ch")) \
        else (e5 & ~0x01)
    pwd = st.get("password", "")
    pwd = "" if pwd is None else str(pwd)
    if len(pwd) > 8 or not all(32 < ord(c) < 127 for c in pwd):
        raise CodeplugError("password: up to 8 printable ASCII characters "
                            "without spaces")
    image[A_PASSWORD:A_PASSWORD + 8] = pwd.encode("ascii").ljust(8, b"\xFF")


def image_to_config(image, header=HEADER, nch=N_CHANNELS):
    return {
        "radio": {"name": header, "channels": nch},
        "settings": settings_from_image(image),
        "channels": [channel_from_image(image, i) for i in range(nch)],
        "extra": {
            "block_0x000": image[0x000:0x008].hex(" "),
            "block_0x008": image[0x008:0x010].hex(" "),
            "block_0x3B8": image[0x3B8:0x3C0].hex(" "),
            "settings_0x3C0": image[0x3C0:0x3C8].hex(" "),
            "settings_0x3C8": image[0x3C8:0x3D0].hex(" "),
            "radio_id_0x3D0": image[0x3D0:0x3D8].hex(" "),
            "tail_0x3D8": image[0x3D8:0x3F0].hex(" "),
        },
    }


def config_to_image(cfg, base=None):
    if base is None:
        base = factory_template()
    image = bytearray(base)
    if not isinstance(cfg, dict):
        raise CodeplugError("config must be a mapping with settings/channels")
    for key, val in (cfg.get("extra") or {}).items():
        n = {"block_0x000": 8, "block_0x008": 8, "block_0x3B8": 8,
             "settings_0x3C0": 8, "settings_0x3C8": 8,
             "radio_id_0x3D0": 8, "tail_0x3D8": 24}.get(key)
        if n is None:
            raise CodeplugError("unknown extra key: %s" % key)
        addr = int(key.split("_")[-1].replace("0x", ""), 16)
        image[addr:addr + n] = _hexbytes(val, n, "extra " + key)
    settings_to_image(cfg.get("settings") or {}, image)
    for ch in cfg.get("channels") or []:
        channel_to_image(ch, image)
    assert len(image) == EEPROM_SIZE
    return bytes(image)


def pmr446_problems(image, nch=N_CHANNELS):
    """list of channel settings outside the PMR446 conditions"""
    problems = []
    for i in range(nch):
        c = channel_from_image(image, i)
        if c["rx"] is None and c["tx"] is None:
            continue
        for key in ("rx", "tx"):
            f = c[key]
            if f is not None and not PMR446_MIN <= f <= PMR446_MAX:
                problems.append("channel %d: %s %.5f MHz is outside PMR446 "
                                "(%.1f-%.1f MHz)" % (i + 1, key.upper(), f,
                                                     PMR446_MIN, PMR446_MAX))
        if c["width"] == "wide":
            problems.append("channel %d: wide bandwidth (PMR446 requires "
                            "narrow, 12.5 kHz)" % (i + 1))
        if c["power"] == "high":
            problems.append("channel %d: high power (PMR446 allows at most "
                            "500 mW ERP)" % (i + 1))
    return problems


def warn_pmr446(image):
    """print a warning for non-PMR446 settings; never blocks"""
    problems = pmr446_problems(image)
    if not problems:
        return problems
    bar = "!" * 72
    sys.stderr.write(
        "%s\nWARNING: this codeplug does not meet the PMR446 conditions:\n  %s\n"
        "The RT668H is type-approved as a licence-free PMR446 radio only.\n"
        "Transmitting with these settings is illegal in most countries\n"
        "unless you hold a suitable licence. You are responsible for its use.\n"
        "%s\n" % (bar, "\n  ".join(problems), bar))
    return problems


# ----------------------------------------------------------------------
# YAML output (hand-rolled, with helpful comments) / input (PyYAML or JSON)
# ----------------------------------------------------------------------
def save_yaml(path, cfg):
    s = cfg["settings"]
    L = []
    L.append("# RT668H codeplug, editable configuration")
    L.append("# Edit and apply with:  python3 rt668h.py build %s out.dat" % path)
    L.append("#                      (then: python3 rt668h.py write out.dat --port COMx)")
    L.append("radio:")
    L.append('  name: "%s"' % cfg["radio"]["name"])
    L.append("  channels: %d          # number of channels the software shows"
             % cfg["radio"]["channels"])
    L.append("")
    L.append("settings:")

    def line(name, val, comment):
        L.append("  %-16s %s  # %s" % (name + ":", val, comment))

    def b(name, val, comment):
        line(name, "on" if val else "off", comment)

    b("beep", s["beep"], "beep tone")
    b("battery_save", s["battery_save"], "battery saver")
    b("voice_ann", s["voice_ann"], "voice annunciation")
    line("scan_mode", s["scan_mode"], "carrier | time (scan resume)")
    b("code_switch", s["code_switch"], "pair/code switch (对码开关)")
    line("reserved_flag_bits", s.get("reserved_flag_bits", 0),
         "reserved bits of the flag byte (leave as-is)")
    line("squelch", s["squelch"], "0-9")
    line("side_key1_short", '"%s"' % s["side_key1_short"],
         "OFF | Scan | Vox | Channel_lock")
    line("tot", s["tot"], "time-out timer, 0=off, 30..180 s")
    line("vox_level", s["vox_level"], "0=off, 1-9")
    line("spec_mode", s["spec_mode"], "spec_code | encryption")
    line("vox_delay", s["vox_delay"], "0.5 - 3.0 s")
    line("side_key1_long", '"%s"' % s["side_key1_long"],
         "OFF | Monitor_Momentary | Scan | Vox | Channel_lock")
    b("roger_beep", s["roger_beep"], "TX end tone")
    b("tx_display_ch", s["tx_display_ch"], "show channel on TX")
    line("password", '"%s"' % s["password"], "R/W password, max 8 chars")
    L.append("")
    L.append("channels:")
    for c in cfg["channels"]:
        L.append("  - ch: %d" % c["ch"])
        L.append("    rx: %s" % ("" if c["rx"] is None else "%.5f" % c["rx"]))
        L.append("    tx: %s" % ("" if c["tx"] is None else "%.5f" % c["tx"]))
        L.append('    enc: "%s"' % c["enc"].replace(" Hz", ""))
        L.append('    dec: "%s"' % c["dec"].replace(" Hz", ""))
        L.append("    power: %-10s # low | high" % c["power"])
        L.append("    width: %-10s # wide | narrow" % c["width"])
        L.append("    scan_add: %-8s # yes | no" % c["scan_add"])
        L.append("    busy_lock: %-8s # on | off" % c["busy_lock"])
        L.append("    scramble: %-8s # yes | no" % c["scramble"])
        L.append("    compander: %-8s # yes | no" % c["compander"])
        L.append("    spec_code: %-8s # on | off (per channel)" % c["spec_code"])
        L.append('    spec_raw: "%s"   # hopping code bytes (kept as-is)' % c["spec_raw"])
    L.append("")
    L.append("extra:                 # raw bytes not modeled yet (leave as-is)")
    for k, v in cfg["extra"].items():
        L.append('  %s: "%s"' % (k, v))
    with open(path, "w", newline="\n") as f:
        f.write("\n".join(L) + "\n")


def load_yaml(path):
    with open(path, "r") as f:
        text = f.read()
    if text.lstrip().startswith("{"):
        return json.loads(text)
    try:
        import yaml
    except ImportError:
        raise SystemError("PyYAML is needed to read YAML configs: "
                          "pip install pyyaml")
    return yaml.safe_load(text)


def show(path, nch):
    header, image = load_dat(path)
    st = settings_from_image(image)
    print("Codeplug : %s   header: %s" % (path, header))
    print("Settings : squelch=%d  tot=%ss  vox=%s/%ss  scan=%s  voice_ann=%s" % (
        st["squelch"], st["tot"], st["vox_level"], st["vox_delay"],
        st["scan_mode"], "on" if st["voice_ann"] else "off"))
    print("           beep=%s save=%s roger=%s spec_mode=%s pwd=%r" % (
        "on" if st["beep"] else "off", "on" if st["battery_save"] else "off",
        "on" if st["roger_beep"] else "off", st["spec_mode"], st["password"]))
    print()
    print("%-4s %-11s %-11s %-10s %-10s %-6s %-6s %s" %
          ("CH", "RX MHz", "TX MHz", "CTC/DCS DEC", "CTC/DCS ENC", "PWR", "WIDTH", "flags"))
    for i in range(nch):
        c = channel_from_image(image, i)
        rx = "%.5f" % c["rx"] if c["rx"] else "-"
        tx = "%.5f" % c["tx"] if c["tx"] else "-"
        print("%-4d %-11s %-11s %-10s %-10s %-6s %-6s %s" %
              (c["ch"], rx, tx, c["dec"], c["enc"], c["power"],
               c["width"], c["spec_raw"]))


# ----------------------------------------------------------------------
# CLI
# ----------------------------------------------------------------------
def _need(path, what):
    if not path:
        raise SystemExit("missing %s file name" % what)
    return path


def _no_overwrite(path, force):
    if os.path.exists(path) and not force:
        raise SystemExit("%s exists - use --force to overwrite" % path)


def cmd_write(args):
    f = _need(args.file, "input")
    if f.lower().endswith((".yaml", ".yml")):
        image = config_to_image(load_yaml(f))
    else:
        _, image = load_dat(f)
    warn_pmr446(image)
    port = args.port or auto_port()

    # 1. back up what is in the radio now (also proves the link works)
    print("Reading current contents of the radio on %s ..." % port)
    _, old = read_radio(port)
    stamp = time.strftime("%Y%m%d-%H%M%S")
    backup = args.backup or "rt668h-backup-%s.dat" % stamp
    save_dat(backup, old)
    print("Backup saved to %s" % backup)
    if radio_id(old) != radio_id(image):
        sys.stderr.write("note: radio ID in the radio is %r, the file has %r "
                         "(the file's value will be written)\n"
                         % (radio_id(old), radio_id(image)))

    # 2. write
    print("Programming radio ...")
    write_radio(port, image)

    # 3. verify
    time.sleep(0.5)
    _, back = read_radio(port)
    expected = prepare_write_image(image)
    diff = [a for a in range(0, EEPROM_SIZE, BLOCK_LEN)
            if back[a:a + BLOCK_LEN] != expected[a:a + BLOCK_LEN]]
    if diff:
        raise SystemExit("VERIFY FAILED: %d block(s) differ after writing: %s\n"
                         "The previous contents are in %s."
                         % (len(diff), ", ".join("0x%03X" % a for a in diff),
                            backup))
    print("Done, verified.")


def main():
    ap = argparse.ArgumentParser(
        description="RT668H (PMR446) radio programmer",
        epilog="commands: ports | show FILE.dat | read FILE.dat | "
               "write FILE(.dat|.yaml) | export FILE.dat [FILE.yaml] | "
               "build FILE.yaml [FILE.dat]")
    ap.add_argument("command",
                    choices=["ports", "read", "write", "show", "export", "build"])
    ap.add_argument("file", nargs="?", default=None)
    ap.add_argument("file_out", nargs="?", default=None)
    ap.add_argument("--port", "-p", default=None,
                    help="serial port, e.g. /dev/ttyUSB0, /dev/cu.usbserial-110 "
                         "or COM7 (default: auto-detect)")
    ap.add_argument("--channels", "-c", type=int, default=N_CHANNELS,
                    help="number of channels to decode (default 16)")
    ap.add_argument("--force", "-f", action="store_true",
                    help="overwrite existing output files")
    ap.add_argument("--backup", help="write: backup file name "
                                     "(default rt668h-backup-<time>.dat)")
    args = ap.parse_args()
    if not 1 <= args.channels <= N_CHANNELS:
        ap.error("--channels must be 1..%d" % N_CHANNELS)

    try:
        if args.command == "ports":
            ports = list_ports()
            if not ports:
                print("no serial ports found")
            for p in ports:
                print("%-32s %s" % (p.device, p.description))

        elif args.command == "show":
            src = _need(args.file, "input")
            show(src, args.channels)
            warn_pmr446(load_dat(src)[1])

        elif args.command == "read":
            out = _need(args.file, "output")
            _no_overwrite(out, args.force)
            port = args.port or auto_port()
            print("Reading radio on %s ..." % port)
            ident, image = read_radio(port)
            save_dat(out, image)
            print("Done: %d bytes -> %s (radio ID %s)"
                  % (len(image), out, radio_id(image) or ident.hex(" ")))

        elif args.command == "write":
            cmd_write(args)

        elif args.command == "export":
            src = _need(args.file, "input")
            out = args.file_out or src.rsplit(".", 1)[0] + ".yaml"
            _no_overwrite(out, args.force)
            header, image = load_dat(src)
            save_yaml(out, image_to_config(image, header, args.channels))
            print("Exported %s -> %s" % (src, out))

        elif args.command == "build":
            src = _need(args.file, "input")
            out = args.file_out or src.rsplit(".", 1)[0] + ".dat"
            _no_overwrite(out, args.force)
            cfg = load_yaml(src)
            image = config_to_image(cfg)
            warn_pmr446(image)
            save_dat(out, image, (cfg.get("radio") or {}).get("name", HEADER))
            print("Built %s -> %s" % (src, out))

    except CodeplugError as e:
        raise SystemExit("error: %s" % e)
    except (serial.SerialException, TimeoutError, RadioError) as e:
        raise SystemExit("radio/serial error: %s" % e)
    except OSError as e:
        raise SystemExit("error: %s" % e)


if __name__ == "__main__":
    main()
