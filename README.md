# RT668H — Radio Programmer

Cross-platform (Linux/Windows/macOS) programmer for the Retevis RT668H analog
PMR446 radio, replacing the Windows-only "RT668H V1.4" software. Works with a
standard USB-serial (Prolific) programming cable/K-plug.

> **Not affiliated with Retevis.** "Retevis" and "RT668H" are only used to
> name the device this tool works with. The protocol was worked out
> independently for interoperability; no vendor code is included. Use at your
> own risk - writing a wrong codeplug can make the radio unusable until it is
> reprogrammed.

> ⚠️ **Legal warning - PMR446.** The RT668H is type-approved as a
> licence-free PMR446 radio: 446.0-446.2 MHz, narrow (12.5 kHz) channels,
> max. 500 mW ERP. This tool does **not** restrict what you program - any
> frequency, wide bandwidth and high power can be written. `show`, `build`
> and `write` print a warning for every channel outside the PMR446
> conditions. Transmitting with such settings is illegal in most countries
> (in Germany an administrative offence under the TKG) unless you hold a
> licence that covers it, and can disturb other radio services. You alone
> are responsible for how you use the radio.

Files in this directory:

| File | Meaning |
|---|---|
| `rt668h.py` | The programmer (see below) |
| `RT668H_standby_codeplug.dat` | Standby codeplug for the backup radios |
| `RT668H_Codeplug_20240513.dat` | Factory default codeplug |

The original Windows software is available from Retevis' support page; it is
not needed and not included here.

Requires `pyserial`; PyYAML is additionally needed for `build` and for
`write` with YAML files. Install either way:

```bash
pip install -r requirements.txt        # classic pip
# or, with uv (no manual install needed):
uv run rt668h.py --help                # resolves dependencies automatically
```

The script also carries PEP 723 inline metadata (`# /// script` block), so
`uv run rt668h.py …` works out of the box.

## Serial interface

9600 baud, 8N1, DTR and RTS asserted. Block addresses in the protocol are
big-endian; frequencies and tone codes inside the EEPROM are BCD stored
least-significant byte first. The radio answers `0x06` (ACK) to control
commands.

### Connection sequence (performed before every read and write)

```
PC -> radio : 02 48 33 32 47 52 41 4D      (STX + "H32GRAM")   # hello
radio -> PC : 06                                              # ACK
PC -> radio : 02
radio -> PC : 8 bytes (ignored)
PC -> radio : 06
radio -> PC : 1 byte
PC -> radio : 05
radio -> PC : 6 bytes (radio ID / password)
```

### Read the whole EEPROM

```
PC -> radio : 06                radio -> PC : 06
loop over addresses 0x000, 0x008 ... 0x3E8 (step 8):
PC -> radio : 52 <addr_hi> <addr_lo> 08         # 'R' + address + length 8
radio -> PC : 57 <addr_hi> <addr_lo> 08 <d0..d7>  # 12-byte response
PC -> radio : 62                                # 'b', finish
```

### Write the whole EEPROM

```
PC -> radio : 06                radio -> PC : 06
loop over addresses 0x000, 0x008 ... 0x3E8:
PC -> radio : 57 <addr_hi> <addr_lo> 08 <d0..d7>  # 'W' + address + data
radio -> PC : 06                                 # ACK per block
PC -> radio : 62                                 # finish
```

Quirk: when writing, the settings flag byte at address **0x3C0** is forced to
`(b & 0xEF) | 0x10` (bit 4 set). `rt668h.py write` replicates this.

## EEPROM layout

126 blocks × 8 bytes = **1008 bytes** (0x000–0x3E7). The Windows software
numbers the blocks 5–130; a block with index *n* lives at address `(n-5)*8`.

| Address | Content |
|---|---|
| 0x000 | `FF`-filled |
| 0x008 | `FF FF FF FF 02 FF FF FF` (unknown) |
| 0x010 + 16·i | channel *i* (i = 0 … 15): RX frequency, 4 bytes |
| 0x018 + 16·i | channel *i*: TX frequency + tones + flag byte |
| 0x3B0–0x3B7 | R/W password, 8 ASCII chars, `FF` padded |
| 0x3C0–0x3C7 | radio settings block (see table below) |
| 0x3C8–0x3CF | radio settings block (see table below) |
| 0x3D0 | radio ID string (e.g. `SMP558` / `SM-558`) |
| 0x3D8–0x3E7 | `FF` |

* **Frequency** encoding: 4 BCD bytes, least-significant byte first,
  value = MHz × 100 000.
  Example: stored `25 06 60 44` → digits `44600625` → `446.00625` MHz.
* **CTC/DCS** (2 bytes per direction, stored little-endian): all-decimal
  digits → CTCSS (`11 48` → "1148" → 114.8 Hz), `8` → DCS normal
  (`80 26` → D026N), `C` → DCS inverted, `FFFF` → OFF.
* **Channel flag byte** (`0x018 + 16·i + 4`):

| Bit | Setting | 0 = | 1 = |
|---|---|---|---|
| 0 | Busy lock | ON | OFF |
| 1 | (set by the vendor software on every channel) | – | – |
| 2 | Bandwidth | Wide | Narrow |
| 3 | **TX power** | **Low** | **High** |
| 4 | Scan add | Yes | No |
| 5 | Scramble | Yes | No |
| 6 | Compander | Yes | No |
| 7 | Spec code (跳频) | ON | OFF |

  Bytes 5–7 of the flag block (`spec_raw`) hold the per-channel
  hopping/spec code (e.g. `25 51 43`), kept as-is.
* **Radio settings block** at 0x3C0 (byte 0 is the per-radio flag byte,
  whose bit 4 is forced to 1 on every write):

| Address | Setting | Values |
|---|---|---|
| 0x3C0 | flag byte: b0 beep, b1 battery save, b2-3 voice annunciation (2=on), b4 reserved, b5 code switch (pairing), b6 scan mode (0=carrier, 1=time), b7 reserved | |
| 0x3C1 | Squelch level | 0–9 |
| 0x3C2 | Side key 1 (short) function code | 0=OFF, 2=Scan, 3=Vox, 4=Channel lock |
| 0x3C3 | Time-out timer | 0=off, 1–6 = 30–180 s |
| 0x3C4 | Vox level | 0=off, 1–9 |
| 0x3C5 | Spec mode | 0=Spec Code, 1=Encryption |
| 0x3C7 | Vox delay | (n+1)·0.5 s → 0.5–3.0 s |
| 0x3C8 | Side key 1 (long) | raw combo index: 0=OFF, 1=Monitor Momentary, 2=Scan, 3=Vox, 4=Channel lock |
| 0x3C9 | Roger beep (TX end tone) | bit 0 |
| 0x3CD | Tx display channel | bit 0 |

  Side key 1 (short) stores **combo index + 1**; side key 1 (long) stores the
  raw combo index.

## The `.dat` codeplug file

The `.dat` file is a log of the write commands:

```
[TC32_Analog_Redio]                                    <- radio name header
57 00 00 08 FF FF FF FF FF FF FF FF                    <- block @ 0x000
57 00 08 08 FF FF FF FF 02 FF FF FF                    <- block @ 0x008
...
57 03 E8 08 FF FF FF FF FF FF FF FF                    <- block @ 0x3E8
```

CRLF line endings (LF is also accepted), uppercase hex, space separated,
trailing space, 1 header + 126 data lines. Files written by `rt668h.py` are
compatible with the Windows software and vice versa.

## The YAML configuration file

`export` converts a `.dat` into a human-editable YAML file that names every
setting; `build` turns an edited YAML back into a `.dat`. `build` starts from
the embedded factory template and patches all named settings in; bytes not
modeled are preserved from the template (and the `extra:` section in the YAML
can override them). Round trips are byte-identical.

```yaml
settings:
  squelch: 3            # 0-9
  tot: 180              # 0=off, 30..180 s
  vox_level: 5          # 0=off, 1-9
  vox_delay: 0.5        # 0.5-3.0 s
  scan_mode: carrier    # carrier | time
  voice_ann: on
  battery_save: on
  beep: on
  roger_beep: off
  tx_display_ch: on
  spec_code: off
  spec_mode: spec_code  # spec_code | encryption
  code_switch: off      # one-key pairing switch
  side_key1_short: "Scan"               # OFF | Scan | Vox | Channel_lock
  side_key1_long: "Monitor Momentary"   # OFF | Monitor_Momentary | Scan | Vox | Channel_lock
  password: ""

channels:
  - ch: 1
    rx: 446.00625
    tx: 446.00625
    enc: "114.8"        # CTCSS Hz or D026N / D026I / off
    dec: "114.8"
    power: low          # low | high
    width: narrow       # wide | narrow
    scan_add: yes
    busy_lock: off
    scramble: no
    compander: no
    spec_code: off
    spec_raw: "25 51 43"
```

## Usage

```bash
# list serial ports (the programming cable is listed first)
python3 rt668h.py ports

# decode a codeplug file (shows settings + all channels)
python3 rt668h.py show RT668H_standby_codeplug.dat

# read the radio into a Windows-software compatible .dat
python3 rt668h.py read myradio.dat               # port is auto-detected
python3 rt668h.py read myradio.dat --port /dev/ttyUSB0   # Linux
python3 rt668h.py read myradio.dat --port /dev/cu.usbserial-110   # macOS
python3 rt668h.py read myradio.dat --port COM7   # Windows

# program the radio from a .dat or a .yaml
python3 rt668h.py write RT668H_standby_codeplug.dat

# edit: export -> edit -> build -> write
python3 rt668h.py export RT668H_standby_codeplug.dat codeplug.yaml
python3 rt668h.py build codeplug.yaml myradio.dat
```

`write` first reads the radio and saves a backup
(`rt668h-backup-<time>.dat`), then programs it and reads it back to verify.
Existing output files are not overwritten unless `--force` is given.
`.dat` files are checked strictly: all 126 blocks must be present.

The radio must be switched on; it accepts programming at any time over the
K-plug. Push the plug in firmly - a half-inserted K-plug is the most common
reason for "radio did not answer".

### Cable drivers

* **Linux:** works out of the box (`/dev/ttyUSB0`; add yourself to the
  `dialout` or `uucp` group).
* **macOS:** use the `/dev/cu.*` device, not `/dev/tty.*`. Genuine Prolific
  PL2303 cables need the Prolific driver from the Mac App Store
  ("PL2303 Serial"); CH340 and FTDI cables work without extra drivers.
  Many cheap cables carry counterfeit or old PL2303 chips (HXA/XA) that
  current drivers reject.
* **Windows:** Prolific driver; use the COM port shown in Device Manager.

## License

MIT - see [LICENSE](LICENSE).
