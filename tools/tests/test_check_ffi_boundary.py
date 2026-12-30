#!/usr/bin/env python3
"""
Tests of the FFI gate itself: the repository as it is has to pass, and every
deliberate violation has to fail.
"""

import os
import shutil
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))

import check_ffi_boundary as gate  # noqa: E402

FSM = "zone_a_plc/src/conveyor_fsm.st"
CONTRACT = "contracts/modbus_registers.json"
CLIENT = "zone_b_edge/crates/modbus-ro-client/src/lib.rs"
LOGGER = "zone_b_edge/crates/telemetry-logger/src/lib.rs"

SEND = "        self.stream.write_all(&req)?;\n"
WRITE_REGISTER_0 = "&[0, 1, 0, 0, 0, 6, 1, 0x06, 0, 0, 0, 1]"

# name: (file, text that is there, text that replaces it)
VIOLATIONS = {
    "the PLC logic reads back a telemetry register": (
        FSM, "  mb_heartbeat         := hbCounter;", "  mb_heartbeat         := mb_heartbeat + 1;"),
    "the contract makes a register writable": (
        CONTRACT, '"access": "RO"', '"access": "RW"'),
    "a write helper with the usual name": (
        CLIENT, SEND, SEND + "        self.write_single_register(0, 1)?;\n"),
    "a write command built by hand": (
        CLIENT, SEND, SEND + "        self.stream.write_all(%s)?;\n" % WRITE_REGISTER_0),
    "the same command sent through the trait": (
        CLIENT, SEND, SEND + "        Write::write_all(&mut self.stream, %s)?;\n" % WRITE_REGISTER_0),
    "the read request turned into a write": (
        CLIENT, SEND, "        req[7] = 0x06;\n" + SEND),
    "a write code among the function codes": (
        CLIENT, "    ReadInputRegisters = 0x04,\n", "    ReadInputRegisters = 0x04,\n    WriteRegister = 0x06,\n"),
    "another crate opens its own connection": (
        LOGGER, "#![forbid(unsafe_code)]\n",
        "#![forbid(unsafe_code)]\npub fn open() { let _ = std::net::TcpStream::connect(\"plc:502\"); }\n"),
    "unsafe code": (
        LOGGER, "#![forbid(unsafe_code)]\n", "#![forbid(unsafe_code)]\npub fn f() { unsafe { } }\n"),
}


class TestGate(unittest.TestCase):

    def errors_with(self, path=None, old=None, new=None):
        with tempfile.TemporaryDirectory() as copy:
            for part in ("contracts", "zone_a_plc", "zone_b_edge"):
                shutil.copytree(os.path.join(ROOT, part), os.path.join(copy, part),
                                ignore=shutil.ignore_patterns("target", "__pycache__"))
            if path:
                target = os.path.join(copy, path)
                with open(target, encoding="utf-8") as f:
                    text = f.read()
                self.assertIn(old, text, "the violation no longer fits the source")
                with open(target, "w", encoding="utf-8") as f:
                    f.write(text.replace(old, new, 1))
            return gate.check_all(copy)

    def test_the_repository_passes(self):
        self.assertEqual(self.errors_with(), [])

    def test_every_violation_fails(self):
        for name, (path, old, new) in VIOLATIONS.items():
            with self.subTest(name):
                self.assertTrue(self.errors_with(path, old, new), "not caught: " + name)


if __name__ == "__main__":
    unittest.main()
