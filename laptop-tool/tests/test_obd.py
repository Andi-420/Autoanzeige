"""Tests ohne Auto und ohne Adapter.

Aufruf im Ordner laptop-tool:  py -m unittest discover tests
(Linux: python3 -m unittest discover tests)
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import obd_decode as dec                 # noqa: E402
import elm327                            # noqa: E402
from elm327 import ELM327, ElmError      # noqa: E402
from live import LiveReader              # noqa: E402
from simulator import VIN, SimulatedELM  # noqa: E402


class DecodeTest(unittest.TestCase):
    def test_obd_with_and_without_spaces(self):
        self.assertEqual(dec.parse_obd("41 0C 1A F8", "410C"), [0x1A, 0xF8])
        self.assertEqual(dec.parse_obd("410C1AF8", "410C"), [0x1A, 0xF8])
        self.assertEqual(dec.parse_obd("SEARCHING...\n410C1AF8", "410C"), [0x1A, 0xF8])
        self.assertIsNone(dec.parse_obd("NO DATA", "410C"))
        self.assertIsNone(dec.parse_obd("?", "410C"))
        self.assertIsNone(dec.parse_obd("", "410C"))

    def test_obd_several_ecus(self):
        r = "41 01 83 07 65 00\n41 01 00 04 00 00"
        self.assertEqual(dec.parse_obd_all(r, "4101"), [[0x83, 7, 0x65, 0], [0, 4, 0, 0]])
        self.assertEqual(dec.parse_obd(r, "4101"), [0x83, 7, 0x65, 0])

    def test_dtc_can_single_frame(self):
        self.assertEqual(dec.parse_dtcs("43 02 01 23 04 56"), ["P0123", "P0456"])
        self.assertEqual(dec.parse_dtcs("43 00"), [])

    def test_dtc_can_multi_frame(self):
        r = "00A\n0: 43 04 01 23 04 56\n1: 07 89 0A BC 00 00"
        self.assertEqual(dec.parse_dtcs(r), ["P0123", "P0456", "P0789", "P0ABC"])

    def test_dtc_multi_frame_padding_ignored(self):
        # Füllbytes 55 hinter der angegebenen Länge dürfen keinen Code ergeben
        r = "008\n0: 43 03 02 99 04 20\n1: 00 16 55 55 55 55 55"
        self.assertEqual(dec.parse_dtcs(r), ["P0299", "P0420", "P0016"])

    def test_dtc_two_ecus_and_duplicates(self):
        r = "43 00\n43 02 04 20 04 20"
        self.assertEqual(dec.parse_dtcs(r), ["P0420"])

    def test_one_byte_answer(self):
        # Antwort auf 04 (Fehler löschen) ist nur ein Byte und keine Längenzeile
        self.assertEqual(dec.messages("44"), ["44"])
        self.assertEqual(dec.messages("44\n44"), ["44", "44"])

    def test_dtc_kline(self):
        self.assertEqual(dec.parse_dtcs("43 01 23 04 56 00 00", is_can=False), ["P0123", "P0456"])

    def test_dtc_other_services_and_letters(self):
        self.assertEqual(dec.parse_dtcs("47 01 C1 00", service="47"), ["U0100"])
        self.assertEqual(dec.parse_dtcs("4A 01 41 23", service="4A"), ["C0123"])
        self.assertEqual(dec.parse_dtcs("43 01 92 34"), ["B1234"])

    def test_dtc_no_data_and_garbage(self):
        self.assertEqual(dec.parse_dtcs("NO DATA"), [])
        self.assertIsNone(dec.parse_dtcs("?"))
        self.assertIsNone(dec.parse_dtcs("CAN ERROR"))

    def test_uds(self):
        st, d = dec.parse_uds("62 11 BD 0C 6F", 0x11BD)
        self.assertEqual(st, dec.UDS_OK)
        self.assertAlmostEqual(((d[0] << 8) | d[1]) / 10.0 - 273.1, 45.2, places=1)
        self.assertEqual(dec.parse_uds("7F 22 31", 0x11BD), (dec.UDS_NEG, 0x31))
        self.assertEqual(dec.parse_uds("NO DATA", 0x11BD), (dec.UDS_NONE, None))

    def test_vin_can(self):
        r = ("014\n0: 49 02 01 57 56 57\n1: 5A 5A 5A 36 4A 5A 41\n"
             "2: 57 30 31 32 33 34 35")
        self.assertEqual(dec.parse_vin(r), "WVWZZZ6JZAW012345")

    def test_vin_kline(self):
        r = ("49 02 01 00 00 00 57\n49 02 02 56 57 5A 5A\n49 02 03 5A 36 4A 5A\n"
             "49 02 04 41 57 30 31\n49 02 05 32 33 34 35")
        self.assertEqual(dec.parse_vin(r), "WVWZZZ6JZAW012345")

    def test_supported(self):
        # Beispiel aus der OBD-Norm: BE 1F A8 13
        pids = dec.parse_supported([0xBE, 0x1F, 0xA8, 0x13], 0)
        self.assertEqual(sorted(pids), [0x01, 0x03, 0x04, 0x05, 0x06, 0x07, 0x0C, 0x0D, 0x0E,
                                        0x0F, 0x10, 0x11, 0x13, 0x15, 0x1C, 0x1F, 0x20])

    def test_voltage(self):
        self.assertEqual(dec.parse_voltage("12.4V"), 12.4)
        self.assertEqual(dec.parse_voltage("14,1V"), 14.1)
        self.assertIsNone(dec.parse_voltage("?"))

    def test_dtc_description(self):
        self.assertIn("Ladedruck", dec.dtc_description("P0299"))
        self.assertIn("herstellerspezifisch", dec.dtc_description("P1297"))
        self.assertIn("Zündung", dec.dtc_description("P0399"))
        self.assertIn("Netzwerk", dec.dtc_description("U0400"))


class UdsDecodeTest(unittest.TestCase):
    def test_uds_dtcs(self):
        st, codes = dec.parse_uds_dtcs("59 02 FF 02 99 00 08 03 01 00 2F")
        self.assertEqual(st, dec.UDS_OK)
        self.assertEqual(codes, [("P0299", 0x00, 0x08), ("P0301", 0x00, 0x2F)])
        self.assertEqual(dec.parse_uds_dtcs("59 02 FF"), (dec.UDS_OK, []))

    def test_uds_dtcs_response_pending_then_answer(self):
        # Steuergerät meldet erst "Antwort folgt" (NRC 78), dann die Daten über mehrere Frames
        r = "7F 19 78\n00B\n0: 59 02 FF 02 99 00\n1: 08 12 97 11 08 00 00"
        st, codes = dec.parse_uds_dtcs(r)
        self.assertEqual(st, dec.UDS_OK)
        self.assertEqual(codes, [("P0299", 0, 8), ("P1297", 0x11, 8)])

    def test_uds_dtcs_negative(self):
        self.assertEqual(dec.parse_uds_dtcs("7F 19 11"), (dec.UDS_NEG, 0x11))
        self.assertEqual(dec.parse_uds_dtcs("7F 19 78"), (dec.UDS_NONE, None))
        self.assertEqual(dec.parse_uds_dtcs("NO DATA"), (dec.UDS_NONE, None))

    def test_status_text(self):
        self.assertIn("aktuell", dec.uds_status_text(0x2F))
        self.assertIn("gespeichert", dec.uds_status_text(0x08))
        self.assertIn("anstehend", dec.uds_status_text(0x04))
        self.assertIn("Warnleuchte", dec.uds_status_text(0x89))

    def test_formulas(self):
        self.assertAlmostEqual(dec.apply_formula("K/10", [0x0C, 0x6F]), 45.2, places=1)
        self.assertEqual(dec.apply_formula("A-40", [0x80]), 88)
        self.assertEqual(dec.apply_formula("C/10", [0xFF, 0x9C]), -10.0)
        self.assertEqual(dec.apply_formula("A*0.75-48", [100]), 27.0)
        self.assertIsNone(dec.apply_formula("K/10", [0x10]))
        self.assertIsNone(dec.apply_formula("gibt es nicht", [1]))

    def test_ascii(self):
        self.assertEqual(dec.ascii_text([0x44, 0x45, 0x4D, 0x4F, 0x20]), "DEMO")
        self.assertEqual(dec.ascii_text([0x0C, 0x6F]), "")


class MisfireDecodeTest(unittest.TestCase):
    def test_mode06_two_tests_multi_frame(self):
        # Zylinder 1: Mittel 10 Fahrten = 4, aktuelle Fahrt = 7
        r = "013\n0: 46 A2 0B 24 00 04\n1: 00 00 FF FF A2 0C 24\n2: 00 07 00 00 FF FF 00"
        tests = dec.parse_mode06(r, 0xA2)
        self.assertEqual(tests, [(0x0B, 0x24, 4, 0, 0xFFFF), (0x0C, 0x24, 7, 0, 0xFFFF)])
        self.assertEqual(dec.misfire_counts(tests), {"cur": 7, "avg": 4})

    def test_mode06_without_spaces_and_errors(self):
        tests = dec.parse_mode06("46A10C240012000000FF", 0xA1)
        self.assertEqual(dec.misfire_counts(tests), {"cur": 0x12, "avg": None})
        self.assertIsNone(dec.parse_mode06("NO DATA", 0xA2))
        self.assertIsNone(dec.parse_mode06("46 A3 0B 24 00 00 00 00 FF FF", 0xA2))
        self.assertEqual(dec.misfire_counts(None), {"cur": None, "avg": None})

    def test_misfire_names(self):
        self.assertEqual(dec.misfire_name(0xA1), "Alle Zylinder")
        self.assertEqual(dec.misfire_name(0xA4), "Zylinder 3")


class SimulatorTest(unittest.TestCase):
    def setUp(self):
        self.elm = ELM327(SimulatedELM(speed=20))
        self.info = self.elm.init()

    def tearDown(self):
        self.elm.close()

    def test_init(self):
        self.assertEqual(self.info["version"], "ELM327 v1.5")
        self.assertEqual(self.info["protocol"], "6")
        self.assertTrue(self.info["ecu_ok"])
        self.assertAlmostEqual(self.info["voltage"], 14.2, delta=0.2)

    def test_dtcs_read_and_clear(self):
        r = self.elm.read_dtcs()
        self.assertTrue(r["mil"])
        self.assertEqual(r["stored"], ["P0299", "P0420", "P0016"])
        self.assertEqual(r["pending"], ["P0301"])
        self.assertEqual(r["permanent"], ["P0420"])
        self.assertTrue(self.elm.clear_dtcs())
        r = self.elm.read_dtcs()
        self.assertFalse(r["mil"])
        self.assertEqual(r["stored"], [])
        self.assertEqual(r["permanent"], ["P0420"])

    def test_vehicle(self):
        self.assertEqual(self.elm.read_vin(), VIN)
        pids = self.elm.read_supported()
        self.assertIn(0x0C, pids)
        self.assertIn(0x4C, pids)

    def test_live(self):
        lr = LiveReader(self.elm)
        v = lr.cycle()
        for key in ("rpm", "boost", "oil", "coolant", "iat", "cat", "timing", "batt", "speed",
                    "map", "baro"):
            self.assertIsNotNone(v[key], key)
        self.assertEqual(v["_oil_source"], "22 11BD")
        self.assertTrue(v["_ecu_ok"])
        self.assertTrue(500 < v["rpm"] < 6000)
        self.assertTrue(-0.8 < v["boost"] < 2.0)
        # Header steht für die Live-Werte auf 7E0, Fehlercodes stellen kurz auf 7DF und zurück
        self.assertTrue(self.elm.header_phys)
        self.elm.read_dtcs()
        self.assertTrue(self.elm.header_phys)

    def test_ecu_info_and_uds_dtcs(self):
        info = dict(self.elm.read_ecu_info())
        self.assertEqual(info["Teilenummer"], "DEMO906000")
        self.assertEqual(info["Fahrgestellnummer"], VIN)
        codes = self.elm.read_uds_dtcs()
        self.assertEqual([c[0] for c in codes], ["P0299", "P0301", "P1297"])
        self.assertFalse(self.elm.header_phys is False)     # bleibt auf 7E0
        self.elm.clear_dtcs()
        self.assertEqual(self.elm.read_uds_dtcs(), [])

    def test_read_did_and_scan(self):
        st, val = self.elm.read_did(0x11BD)
        self.assertEqual(st, dec.UDS_OK)
        self.assertEqual(len(val), 2)
        self.assertEqual(self.elm.read_did(0x1234), (dec.UDS_NEG, 0x31))
        events = list(self.elm.scan_dids(0x1030, 0x10AF))
        hits = [e[1] for e in events if e[0] == "hit"]
        self.assertEqual(hits, [0x1040, 0x10A0])
        progress = [e for e in events if e[0] == "progress"]
        self.assertEqual(progress[-1][1:], (0x10AF, 1.0))

    def test_live_custom_did(self):
        custom = [{"did": 0x1040, "name": "KW (UDS)", "fml": "K/10", "unit": "°C", "nd": 1}]
        lr = LiveReader(self.elm, custom)
        v = lr.cycle()
        self.assertAlmostEqual(v["did_1040"], v["coolant"], delta=1.0)
        lr.set_custom([])
        self.assertNotIn("did_1040", lr.cycle())

    def test_misfire(self):
        rows = self.elm.read_misfire()
        self.assertEqual([m for m, _ in rows], [0xA1, 0xA2, 0xA3, 0xA4])
        c = dict(rows)
        self.assertEqual(c[0xA2]["avg"], 4)
        self.assertEqual(c[0xA3], {"cur": 0, "avg": 1})
        self.assertEqual(c[0xA1]["cur"], c[0xA2]["cur"])
        self.assertTrue(self.elm.header_phys)

    def test_misfire_not_supported(self):
        self.elm.port._obd_orig = self.elm.port._obd
        self.elm.port._obd = lambda c: "NO DATA" if c.startswith("06") else self.elm.port._obd_orig(c)
        with self.assertRaises(ElmError):
            self.elm.read_misfire()
        self.elm.is_can = False
        with self.assertRaises(ElmError):
            self.elm.read_misfire()

    def test_uds_needs_can(self):
        self.elm.is_can = False
        with self.assertRaises(ElmError):
            self.elm.read_uds_dtcs()

    def test_ignition_off_then_on(self):
        elm = ELM327(SimulatedELM(ignition=False))
        info = elm.init()
        self.assertFalse(info["ecu_ok"])
        self.assertIsNone(info["protocol"])
        lr = LiveReader(elm)
        v = lr.cycle()
        self.assertFalse(v["_ecu_ok"])
        self.assertIsNone(v["rpm"])
        self.assertIsNotNone(v["batt"])         # Spannung misst der Adapter selbst
        with self.assertRaises(ElmError):
            elm.read_dtcs()
        elm.port.ignition = True                # Zündung an
        lr.cycle()
        self.assertEqual(elm.protocol, "6")
        v = lr.cycle()
        self.assertTrue(v["_ecu_ok"])
        self.assertIsNotNone(v["oil"])
        self.assertTrue(elm.header_phys)

    def test_adapter_gone(self):
        lr = LiveReader(self.elm)
        lr.cycle()
        self.elm.port.read = lambda size=1: b""     # Adapter schweigt
        self.elm.port.write = lambda data: len(data)
        for it in lr._items:
            it.due = 0
        with self.assertRaises(ElmError):
            lr.cycle()          # nach 3 Befehlen ohne Antwort: Fehlermeldung


class OilSourceTest(unittest.TestCase):
    """Öltemperatur: nur bei 'Kennnummer unbekannt' auf die Standard-PID wechseln."""

    def source_after(self, nrc):
        elm = ELM327(SimulatedELM())
        elm.init()
        live = LiveReader(elm)
        elm.uds_read = lambda did, timeout=1.5: (dec.UDS_NEG, nrc)
        self.assertIsNone(live._oil())
        return live.oil_source

    def test_busy_keeps_did(self):
        self.assertEqual(self.source_after(0x21), "22 11BD")

    def test_unknown_did_switches(self):
        self.assertEqual(self.source_after(0x31), "015C")


class PortTest(unittest.TestCase):
    """Anschlüsse und Fehlermeldungen unter Windows und Linux."""

    def setUp(self):
        self._win = elm327.IS_WINDOWS

    def tearDown(self):
        elm327.IS_WINDOWS = self._win

    def _ports(self, show_all):
        class P:
            def __init__(self, device, description, hwid):
                self.device, self.description, self.hwid = device, description, hwid

        class LP:
            @staticmethod
            def comports():
                return [P("/dev/ttyS4", "n/a", "n/a"), P("/dev/rfcomm0", "n/a", "n/a"),
                        P("/dev/ttyS0", "ttyS0", "PNP0501"),
                        P("/dev/ttyUSB0", "USB-Serial Controller D", "USB VID:PID=067B:2303"),
                        P("/dev/ttyACM0", "ELM", "USB VID:PID=0483:5740")]

        old = elm327.list_ports
        elm327.list_ports = LP
        try:
            return elm327.list_serial_ports(show_all=show_all)
        finally:
            elm327.list_ports = old

    def test_linux_usb_and_bluetooth_first(self):
        elm327.IS_WINDOWS = False
        ports = self._ports(show_all=True)
        self.assertEqual([d for d, _ in ports],
                         ["/dev/ttyUSB0", "/dev/ttyACM0", "/dev/rfcomm0", "/dev/ttyS0", "/dev/ttyS4"])
        self.assertEqual(ports[2][1], "Bluetooth (rfcomm)")

    def test_linux_only_active_ports(self):
        """Leere /dev/ttyS* ohne Hardware ausblenden, Schalter 'alle' zeigt sie wieder."""
        elm327.IS_WINDOWS = False
        self.assertEqual([d for d, _ in self._ports(show_all=False)],
                         ["/dev/ttyUSB0", "/dev/ttyACM0", "/dev/rfcomm0", "/dev/ttyS0"])
        elm327.IS_WINDOWS = True
        self.assertEqual(len(self._ports(show_all=False)), 5)

    def test_linux_messages(self):
        elm327.IS_WINDOWS = False
        e = elm327._open_error("/dev/ttyUSB0", Exception(
            "[Errno 13] could not open port /dev/ttyUSB0: [Errno 13] Permission denied: '/dev/ttyUSB0'"))
        self.assertIn("dialout", str(e))
        e = elm327._open_error("/dev/ttyUSB0", Exception(
            "[Errno 2] could not open port /dev/ttyUSB0: [Errno 2] No such file or directory"))
        self.assertIn("gibt es nicht", str(e))
        e = elm327._open_error("/dev/ttyUSB0", Exception(
            "Could not exclusively lock port /dev/ttyUSB0: [Errno 11] Resource temporarily unavailable"))
        self.assertIn("belegt", str(e))
        self.assertIn("apt install python3-serial", elm327.pyserial_hint())

    def test_windows_messages(self):
        elm327.IS_WINDOWS = True
        e = elm327._open_error("COM3", Exception("could not open port 'COM3': PermissionError(13, "
                                                 "'Zugriff verweigert', None, 5)"))
        self.assertIn("belegt", str(e))
        self.assertIn("start.bat", elm327.pyserial_hint())

    @unittest.skipUnless(os.name == "posix" and elm327.serial is not None, "nur Linux mit pyserial")
    def test_real_serial_path_with_pty(self):
        """Echter pyserial-Weg über ein virtuelles Kabel (pty) mit dem Simulator am anderen Ende."""
        import pty
        import threading
        master, slave = pty.openpty()
        sim = SimulatedELM()
        stop = threading.Event()

        def serve():
            buf = b""
            while not stop.is_set():
                try:
                    data = os.read(master, 256)
                except OSError:
                    return
                buf += data
                while b"\r" in buf:
                    line, buf = buf.split(b"\r", 1)
                    sim.write(line + b"\r")
                    out = b""
                    while sim.in_waiting:
                        out += sim.read(sim.in_waiting)
                    os.write(master, out)

        t = threading.Thread(target=serve, daemon=True)
        t.start()
        path = os.ttyname(slave)
        try:
            elm = elm327.open_adapter(path, baud="38400")
            self.assertEqual(elm.baud, 38400)
            with self.assertRaises(ElmError) as cm:      # zweites Öffnen: Port ist gesperrt
                elm327.open_adapter(path, baud="38400")
            self.assertIn("belegt", str(cm.exception))
            elm.close()
        finally:
            stop.set()
            os.close(slave)
            os.close(master)


if __name__ == "__main__":
    unittest.main()
