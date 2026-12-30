#!/usr/bin/env python3
"""
check_ffi_boundary.py - CI-enforced Freedom From Interference (FFI) gate.

Verifies the architectural isolation between:
  * Zone A (Hard Real-Time Safety PLC, IEC 61131-3 ST in zone_a_plc/)
  * Zone B (Safe Rust Edge Telemetry & Advisory ML in zone_b_edge/)

Checks enforced (any failure returns exit code 1):
  1. Contract immutability (contracts/modbus_registers.json):
     - Only read-only Modbus function codes (FC03 / FC04) are permitted.
     - Forbidden write codes (FC05, FC06, FC15, FC16) are explicitly blocked.
     - Every register is access="RO" with contiguous addresses 0..N-1.
  2. Zone A unidirectional dataflow (zone_a_plc/src/conveyor_fsm.st):
     - Every register in contracts/modbus_registers.json is declared in
       VAR_GLOBAL with the exact matching IEC type.
     - Every mb_* register is written unconditionally once per scan.
     - ZERO mb_* registers are ever READ by Zone A control logic (so even
       corrupted holding-register memory cannot influence safety decisions).
  3. Zone B Safe Rust read-only enforcement (zone_b_edge/):
     - Every crate root declares `#![forbid(unsafe_code)]`.
     - Zero `unsafe` blocks or Modbus write identifiers exist anywhere in
       Zone B production Rust source files.
     - The connection to the PLC is used only as listed in
       ALLOWED_CONNECTION_USES. The one thing it sends is the request built by
       encode_read_request, with a function code that the contract allows.
     - No crate except modbus-ro-client opens a connection.
     - TelemetryFrame fields in modbus-ro-client match contracts/modbus_registers.json
       1:1 in name, type, and register order.
  4. Public-repo IP hygiene:
     - Zero proprietary PLC IDE dumps (.plcprj, .imgx, .wkpx), third-party
       PDFs/DOCX, or generated OpenPLC build/ directories exist in the repo.

Only the Python standard library is used.
"""

import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import st_check  # noqa: E402

FORBIDDEN_EXTS = (".pdf", ".docx", ".plcprj", ".imgx", ".wkpx")
FORBIDDEN_RUST_PATTERNS = [
    (re.compile(r"\bunsafe\s*\{"), "unsafe block"),
    (re.compile(r"\bunsafe\s+fn\b"), "unsafe fn"),
    (re.compile(r"\bwrite_single_coil\b", re.I), "Modbus FC05 write_single_coil"),
    (re.compile(r"\bwrite_single_register\b", re.I), "Modbus FC06 write_single_register"),
    (re.compile(r"\bwrite_multiple_coils\b", re.I), "Modbus FC15 write_multiple_coils"),
    (re.compile(r"\bwrite_multiple_registers\b", re.I), "Modbus FC16 write_multiple_registers"),
    (re.compile(r"\bmask_write_register\b", re.I), "Modbus FC22 mask_write_register"),
    (re.compile(r"\bread_write_multiple_registers\b", re.I), "Modbus FC23 read_write_multiple_registers"),
]

# Every line of production code that may touch the connection to the PLC. Anything
# else fails the gate until somebody has reviewed it and adds it here.
ALLOWED_CONNECTION_USES = {
    "stream: TcpStream,",
    "let stream = TcpStream::connect_timeout(&sock_addr, timeout)?;",
    "stream.set_read_timeout(Some(timeout))?;",
    "stream.set_write_timeout(Some(timeout))?;",
    "stream.set_nodelay(true)?;",
    "stream,",
    "let req = encode_read_request(tx_id, self.unit_id, self.fc, start_addr, quantity)?;",
    "self.stream.write_all(&req)?;",
    "self.stream.read_exact(&mut mbap)?;",
    "self.stream.read_exact(&mut pdu)?;",
}
CONNECTION_TYPES = re.compile(r"\b(TcpStream|UdpSocket|UnixStream|UnixDatagram)\b")


def strip_rust_comments_and_tests(src):
    """Return production Rust source without comments or `#[cfg(test)]` tail."""
    # Split off inline unit tests (`#[cfg(test)] mod tests { ... }` at file end)
    m = re.search(r"^\s*#\[cfg\(test\)\]", src, re.M)
    prod = src[:m.start()] if m else src
    prod = re.sub(r"/\*.*?\*/", "", prod, flags=re.S)
    prod = re.sub(r"//[^\n]*", "", prod)
    return prod


def collect_st_reads_and_writes(stmts):
    """Collect (reads_set, unconditional_writes_list, all_writes_set) from ST AST."""
    reads = set()
    uncond_writes = []
    all_writes = set()

    def walk_expr(e):
        k = e[0]
        if k == "var":
            reads.add(e[1])
        elif k in ("not", "neg"):
            walk_expr(e[1])
        elif k == "bin":
            walk_expr(e[2])
            walk_expr(e[3])
        elif k == "fn":
            for arg in e[2]:
                walk_expr(arg)

    def walk_stmts(sl, in_cond):
        for s in sl:
            if s[0] == "assign":
                _, name, expr, _ = s
                walk_expr(expr)
                all_writes.add(name)
                if not in_cond:
                    uncond_writes.append(name)
            elif s[0] == "if":
                for cond, body in s[1]:
                    walk_expr(cond)
                    walk_stmts(body, True)
                walk_stmts(s[2], True)
            elif s[0] == "call":
                for _, (expr, _) in s[2].items():
                    walk_expr(expr)

    walk_stmts(stmts, False)
    return reads, uncond_writes, all_writes


def check_contract(root):
    errors = []
    path = os.path.join(root, "contracts", "modbus_registers.json")
    with open(path, encoding="utf-8") as f:
        contract = json.load(f)

    t = contract["transport"]
    allowed = set(t["allowed_function_codes"])
    forbidden = set(t["forbidden_function_codes"])
    if not allowed or not allowed.issubset({3, 4}):
        errors.append("contract: allowed_function_codes must be a non-empty subset of {3, 4}, got %r" % (allowed,))
    for fc in (5, 6, 15, 16):
        if fc not in forbidden:
            errors.append("contract: forbidden_function_codes must block FC%02d" % fc)

    regs = contract["registers"]
    if t["atomic_block_start"] != 0 or t["atomic_block_count"] != len(regs):
        errors.append("contract: atomic_block_start/count mismatch with registers length")

    seen_plc, seen_rust = set(), set()
    for idx, reg in enumerate(regs):
        if reg["address"] != idx:
            errors.append("contract: register %s address %d != contiguous index %d"
                          % (reg["plc_var"], reg["address"], idx))
        if reg["access"] != "RO":
            errors.append("contract: register %s has access=%r (must be 'RO')"
                          % (reg["plc_var"], reg["access"]))
        if not reg["plc_var"].startswith("mb_"):
            errors.append("contract: register plc_var %r must start with 'mb_'" % reg["plc_var"])
        if reg["plc_var"] in seen_plc or reg["rust_field"] in seen_rust:
            errors.append("contract: duplicate register name %s / %s" % (reg["plc_var"], reg["rust_field"]))
        seen_plc.add(reg["plc_var"])
        seen_rust.add(reg["rust_field"])

    return contract, errors


def check_zone_a(root, contract):
    errors = []
    fsm_path = os.path.join(root, "zone_a_plc", "src", "conveyor_fsm.st")
    slip_path = os.path.join(root, "zone_a_plc", "src", "slip_monitor.st")
    ast = st_check.load([slip_path, fsm_path])

    prog = ast.programs.get("conveyor_fsm")
    if prog is None:
        return ["zone_a: PROGRAM conveyor_fsm not found in conveyor_fsm.st"]

    reads, uncond_writes, all_writes = collect_st_reads_and_writes(prog["body"])

    for reg in contract["registers"]:
        var = reg["plc_var"]
        want_typ = reg["plc_type"]
        if var not in ast.globals:
            errors.append("zone_a: contract register %s missing from VAR_GLOBAL" % var)
            continue
        actual_typ = ast.globals[var][0]
        if actual_typ != want_typ:
            errors.append("zone_a: register %s type %s != contract %s" % (var, actual_typ, want_typ))
        if var in reads:
            errors.append("zone_a: FFI VIOLATION: %s is READ by PLC control logic (must be write-only outward)" % var)
        if uncond_writes.count(var) != 1:
            errors.append("zone_a: register %s must be written unconditionally exactly once per scan (found %d)"
                          % (var, uncond_writes.count(var)))
        if var not in all_writes:
            errors.append("zone_a: register %s is never written" % var)

    # Also ensure NO extra undocumented mb_* globals exist or are read
    for gname in ast.globals:
        if gname.startswith("mb_") and gname not in {r["plc_var"] for r in contract["registers"]}:
            errors.append("zone_a: undocumented mb_* global %s not listed in contracts/modbus_registers.json" % gname)

    return errors


def check_connection(prod, contract):
    """modbus-ro-client may send one thing to the PLC: an encoded read request."""
    errors = []
    for line in (raw.strip() for raw in prod.splitlines()):
        if re.search(r"\b(stream|req)\b", line) and line not in ALLOWED_CONNECTION_USES:
            errors.append("zone_b: FFI VIOLATION: use of the PLC connection that nobody reviewed: %s" % line)
    allowed = set(contract["transport"]["allowed_function_codes"])
    m = re.search(r"enum\s+ReadFunctionCode\s*\{(.*?)\}", prod, re.S)
    codes = {int(c, 16) for c in re.findall(r"=\s*0x([0-9A-Fa-f]+)", m.group(1))} if m else set()
    if not codes or not codes <= allowed:
        errors.append("zone_b: FFI VIOLATION: ReadFunctionCode has %s, the contract allows %s"
                      % (sorted(codes), sorted(allowed)))
    return errors


def check_zone_b(root, contract):
    errors = []
    crates_dir = os.path.join(root, "zone_b_edge", "crates")
    if not os.path.isdir(crates_dir):
        return ["zone_b: crates directory missing"]

    crates = sorted(d for d in os.listdir(crates_dir) if os.path.isdir(os.path.join(crates_dir, d)))
    if not crates:
        return ["zone_b: no Rust crates found"]

    for crate in crates:
        src_dir = os.path.join(crates_dir, crate, "src")
        root_candidates = [os.path.join(src_dir, fn) for fn in ("lib.rs", "main.rs")
                           if os.path.isfile(os.path.join(src_dir, fn))]
        if not root_candidates:
            errors.append("zone_b: crate %s has neither src/lib.rs nor src/main.rs" % crate)
            continue
        for rc in root_candidates:
            with open(rc, encoding="utf-8") as f:
                head = f.read()
            if "#![forbid(unsafe_code)]" not in head:
                errors.append("zone_b: %s missing #![forbid(unsafe_code)]" % os.path.relpath(rc, root))

        for dirpath, _, filenames in os.walk(src_dir):
            for fn in sorted(filenames):
                if not fn.endswith(".rs"):
                    continue
                fpath = os.path.join(dirpath, fn)
                with open(fpath, encoding="utf-8") as f:
                    prod = strip_rust_comments_and_tests(f.read())
                for pat, label in FORBIDDEN_RUST_PATTERNS:
                    if pat.search(prod):
                        errors.append("zone_b: FFI VIOLATION in %s: forbidden %s"
                                      % (os.path.relpath(fpath, root), label))
                if crate == "modbus-ro-client":
                    errors.extend(check_connection(prod, contract))
                elif CONNECTION_TYPES.search(prod):
                    errors.append("zone_b: FFI VIOLATION in %s: only modbus-ro-client may open a connection"
                                  % os.path.relpath(fpath, root))

    # Verify TelemetryFrame fields in modbus-ro-client match contract 1:1 in exact order
    client_lib = os.path.join(crates_dir, "modbus-ro-client", "src", "lib.rs")
    if not os.path.isfile(client_lib):
        errors.append("zone_b: modbus-ro-client/src/lib.rs not found")
    else:
        with open(client_lib, encoding="utf-8") as f:
            src = f.read()
        m = re.search(r"pub\s+struct\s+TelemetryFrame\s*\{(.*?)\}", src, re.S)
        if not m:
            errors.append("zone_b: pub struct TelemetryFrame not found in modbus-ro-client/src/lib.rs")
        else:
            fields = re.findall(r"pub\s+([a-z0-9_]+)\s*:\s*([a-z0-9_]+)\s*,", m.group(1))
            expected = [(r["rust_field"], r["rust_type"]) for r in contract["registers"]]
            if fields != expected:
                errors.append("zone_b: TelemetryFrame fields %r != contract %r" % (fields, expected))

    return errors


def check_ip_hygiene(root):
    errors = []
    for dirpath, dirnames, filenames in os.walk(root):
        dirnames[:] = [d for d in dirnames if d not in (".git", "target", "__pycache__")]
        rel_dir = os.path.relpath(dirpath, root)
        if os.path.basename(dirpath) == "build" and "sim/openplc" in rel_dir.replace("\\", "/"):
            errors.append("hygiene: generated OpenPLC build/ directory found at %s" % rel_dir)
        for fn in filenames:
            if fn.lower().endswith(FORBIDDEN_EXTS):
                errors.append("hygiene: forbidden third-party/proprietary artifact %s"
                              % os.path.join(rel_dir, fn))
    return errors


def check_all(root):
    contract, errors = check_contract(root)
    if not errors:
        errors.extend(check_zone_a(root, contract))
        errors.extend(check_zone_b(root, contract))
    errors.extend(check_ip_hygiene(root))
    return errors


def main():
    root = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else ".")
    errors = check_all(root)
    if errors:
        for e in errors:
            print("ERROR   %s" % e)
        print("ffi_boundary: FAILED (%d violation(s))" % len(errors))
        return 1
    print("ffi_boundary: OK (RO contract, Zone A write-only telemetry, Zone B Safe Rust RO, IP hygiene)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
