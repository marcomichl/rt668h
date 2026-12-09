#!/usr/bin/env python3
"""Tests for rt668h.py. Run with:  python3 -m unittest -v test_rt668h"""

import os
import tempfile
import unittest
from unittest import mock

import rt668h as r

HERE = os.path.dirname(os.path.abspath(__file__))
FACTORY = os.path.join(HERE, "RT668H_Codeplug_20240513.dat")
STANDBY = os.path.join(HERE, "RT668H_standby_codeplug.dat")


class FakeRadio:
    """Emulates the RT668H serial protocol on top of an EEPROM image."""

    def __init__(self, image, **kw):
        self.eeprom = bytearray(image)
        self.out = bytearray()
        self.timeout = kw.get("timeout")
        self.dtr = self.rts = False
        self.state = "idle"
        self.pending = bytearray()

    # pyserial API used by rt668h.Radio
    def reset_input_buffer(self):
        self.out.clear()

    def reset_output_buffer(self):
        pass

    def flush(self):
        pass

    def close(self):
        pass

    def read(self, n):
        data, self.out = bytes(self.out[:n]), self.out[n:]
        return data

    def write(self, data):
        self.pending += data
        self._process()

    def _process(self):
        p = self.pending
        while p:
            if p.startswith(r.CMD_HELLO):
                del p[:8]
                self.out += b"\x06"
                self.state = "hello"
            elif self.state == "hello" and p[0] == 0x02:
                del p[:1]
                self.out += b"P32GRAM\x00"
                self.state = "h1"
            elif self.state == "h1" and p[0] == 0x06:
                del p[:1]
                self.out += b"\x06"
                self.state = "h2"
            elif self.state == "h2" and p[0] == 0x05:
                del p[:1]
                self.out += b"SMP558"
                self.state = "h3"
            elif self.state == "h3" and p[0] == 0x06:
                del p[:1]
                self.out += b"\x06"
                self.state = "data"
            elif self.state == "data" and p[0] == r.CMD_READ:
                if len(p) < 4:
                    return
                a = (p[1] << 8) | p[2]
                del p[:4]
                self.out += bytes([0x57, a >> 8, a & 0xFF, 8]) + \
                    self.eeprom[a:a + 8]
            elif self.state == "data" and p[0] == r.CMD_WRITE:
                if len(p) < 12:
                    return
                a = (p[1] << 8) | p[2]
                self.eeprom[a:a + 8] = p[4:12]
                del p[:12]
                self.out += b"\x06"
            elif p[0] == r.CMD_END:
                del p[:1]
                self.state = "idle"
            else:
                raise AssertionError("unexpected byte 0x%02X in state %s"
                                     % (p[0], self.state))


class TestDatFiles(unittest.TestCase):
    def test_template_equals_factory_file(self):
        _, img = r.load_dat(FACTORY)
        self.assertEqual(img, r.factory_template())

    def test_roundtrip_dat_yaml_dat(self):
        for path in (FACTORY, STANDBY):
            header, img = r.load_dat(path)
            with tempfile.TemporaryDirectory() as d:
                y = os.path.join(d, "x.yaml")
                r.save_yaml(y, r.image_to_config(img, header))
                img2 = r.config_to_image(r.load_yaml(y))
                self.assertEqual(img, img2, path)
                out = os.path.join(d, "x.dat")
                r.save_dat(out, img2, header)
                self.assertEqual(r.load_dat(out), (header, img))

    def test_truncated_file_rejected(self):
        lines = r.FACTORY_TEMPLATE.splitlines()
        with self.assertRaisesRegex(r.CodeplugError, "missing"):
            r.parse_dat_lines(lines[:50])

    def test_garbage_and_duplicates_rejected(self):
        lines = r.FACTORY_TEMPLATE.splitlines()
        for bad in (lines + [lines[5]],                       # duplicate
                    lines[:5] + ["57 00 28 08 FF"] + lines[6:],  # short
                    lines[:5] + ["57 00 29 08" + " FF" * 8] + lines[6:],
                    lines[:5] + ["57 00 28 08 ZZ" + " FF" * 7] + lines[6:],
                    lines[1:]):                               # no header
            with self.assertRaises(r.CodeplugError):
                r.parse_dat_lines(bad)


class TestConfig(unittest.TestCase):
    def setUp(self):
        self.img = bytearray(r.factory_template())

    def test_spec_raw_length_checked(self):
        with self.assertRaises(r.CodeplugError):
            r.channel_to_image({"ch": 1, "rx": 446.00625, "spec_raw": "25 51"},
                               self.img)
        self.assertEqual(len(self.img), r.EEPROM_SIZE)

    def test_extra_length_checked(self):
        with self.assertRaises(r.CodeplugError):
            r.config_to_image({"extra": {"block_0x008": "FF FF"}})

    def test_yaml_on_is_not_a_tone(self):
        with self.assertRaises(r.CodeplugError):
            r.channel_to_image({"ch": 1, "rx": 446.00625, "dec": True}, self.img)
        r.channel_to_image({"ch": 1, "rx": 446.00625, "dec": False}, self.img)
        self.assertEqual(r.channel_from_image(self.img, 0)["dec"], "OFF")

    def test_tones(self):
        r.channel_to_image({"ch": 2, "rx": 446.01875, "enc": "D023N",
                            "dec": "88.5"}, self.img)
        c = r.channel_from_image(self.img, 1)
        self.assertEqual((c["enc"], c["dec"]), ("D023N", "88.5 Hz"))
        for bad in ("D029N", "D02N", "1.0", "abc"):
            with self.assertRaises(r.CodeplugError):
                r.enc_tone(bad)

    def test_unknown_side_key_does_not_crash(self):
        self.img[0x3C2] = 5
        self.assertEqual(r.settings_from_image(self.img)["side_key1_short"], 5)

    def test_setting_ranges(self):
        for st in ({"squelch": 10}, {"tot": 210}, {"tot": 45},
                   {"vox_level": 12}, {"vox_delay": 5},
                   {"password": "123456789"}, {"spec_mode": "foo"}):
            with self.assertRaises(r.CodeplugError, msg=st):
                r.settings_to_image(st, bytearray(self.img))

    def test_pmr446_warning_does_not_block(self):
        self.assertEqual(r.pmr446_problems(self.img), [])
        r.channel_to_image({"ch": 3, "rx": 146.52, "tx": 146.52}, self.img)
        r.channel_to_image({"ch": 4, "rx": 446.04375, "width": "wide",
                            "power": "high"}, self.img)
        with mock.patch("sys.stderr") as err:
            probs = r.warn_pmr446(self.img)
        self.assertEqual(len(probs), 4)
        self.assertIn("WARNING", "".join(c.args[0] for c in
                                         err.write.call_args_list))


class TestProtocol(unittest.TestCase):
    def test_read_write_verify(self):
        _, start = r.load_dat(FACTORY)
        _, target = r.load_dat(STANDBY)
        fake = FakeRadio(start)
        with mock.patch.object(r.serial, "Serial", lambda **kw: fake):
            ident, img = r.read_radio("fake")
            self.assertEqual((ident, img), (b"SMP558", start))
            r.write_radio("fake", target)
            _, back = r.read_radio("fake")
        self.assertEqual(back, r.prepare_write_image(target))
        self.assertTrue(back[0x3C0] & 0x10)


if __name__ == "__main__":
    unittest.main()
