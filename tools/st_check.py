#!/usr/bin/env python3
"""
st_check.py - small IEC 61131-3 Structured Text checker and simulator.

It understands the subset of ST used in:
  * zone_a_plc/src/conveyor_fsm.st
  * zone_a_plc/src/conveyor_estop.st
  * zone_a_plc/src/slip_monitor.st
  * sim/openplc/conveyor_plant (OpenPLC project, via openplc_project.py)

Supported constructs:
  * CONFIGURATION / RESOURCE / VAR_GLOBAL (with := initialisers) / TASK / PROGRAM
  * FUNCTION_BLOCK ... END_FUNCTION_BLOCK (standalone or instantiated in PROGRAM/FB)
  * VAR_EXTERNAL, VAR_INPUT, VAR_OUTPUT, VAR (with optional := initialisers)
  * IF / ELSIF / ELSE / END_IF, assignments, FB calls with named parameters
  * Built-in conversions INT_TO_REAL(...), REAL_TO_INT(...)
  * BOOL, TIME, INT, DINT, UINT, REAL expressions:
    NOT, unary -, *, /, +, -, <, >, <=, >=, =, <>, AND/&, XOR, OR

It is NOT the Arduino PLC IDE compiler. It does three things:
  1. parse    - strict syntax check (fails on anything it does not understand);
  2. lint     - static checks: undeclared / unused variables, type mismatches
                (including VAR_GLOBAL initialisers), unknown FB pins, double
                coils, multiple calls to the same FB instance, outputs never
                written, inputs written by the program;
  3. simulate - runs a PROGRAM or FUNCTION_BLOCK scan by scan with IEC 61131-3
                reference behaviour of RS, SR, R_TRIG, F_TRIG, TON, TOF and
                nested user-defined FUNCTION_BLOCK instances.

Only the Python standard library is used (Python 3.8+).
"""

import argparse
import re
import sys

# --------------------------------------------------------------------------
# Lexer
# --------------------------------------------------------------------------

KEYWORDS = {
    "CONFIGURATION", "END_CONFIGURATION", "RESOURCE", "END_RESOURCE", "ON",
    "VAR_GLOBAL", "VAR_EXTERNAL", "VAR", "VAR_INPUT", "VAR_OUTPUT", "END_VAR",
    "TASK", "WITH", "PROGRAM", "END_PROGRAM",
    "FUNCTION_BLOCK", "END_FUNCTION_BLOCK",
    "IF", "THEN", "ELSIF", "ELSE", "END_IF",
    "NOT", "AND", "OR", "XOR", "TRUE", "FALSE", "CONSTANT",
}

TOKEN_RE = re.compile(r"""
    (?P<ws>\s+)
  | (?P<comment>\(\*.*?\*\))
  | (?P<linecomment>//[^\n]*)
  | (?P<time>(?:T|TIME)\#[0-9_.a-zA-Z]+)
  | (?P<number>[0-9][0-9_]*(?:\.[0-9_]+)?)
  | (?P<ident>[A-Za-z_][A-Za-z0-9_]*)
  | (?P<op>:=|=>|<>|<=|>=|[:;,().=<>&+\-*/])
""", re.VERBOSE | re.DOTALL)


class STError(Exception):
    pass


class Tok:
    __slots__ = ("kind", "val", "line")

    def __init__(self, kind, val, line):
        self.kind, self.val, self.line = kind, val, line

    def __repr__(self):
        return "%s(%r)@%d" % (self.kind, self.val, self.line)


def tokenize(src):
    pos, line, out = 0, 1, []
    while pos < len(src):
        if src.startswith("(*", pos) and "*)" not in src[pos:]:
            raise STError("line %d: unterminated comment" % line)
        m = TOKEN_RE.match(src, pos)
        if not m:
            raise STError("line %d: unexpected character %r" % (line, src[pos]))
        kind, text = m.lastgroup, m.group()
        if kind == "ident" and text.upper() in KEYWORDS:
            out.append(Tok("kw", text.upper(), line))
        elif kind in ("ident", "number", "time", "op"):
            out.append(Tok(kind, text, line))
        line += text.count("\n")
        pos = m.end()
    out.append(Tok("eof", "", line))
    return out


def parse_time(text, line):
    """T#3000ms, T#3s, T#1m30s ... -> milliseconds (int)."""
    body = text.split("#", 1)[1].replace("_", "").lower()
    total, found = 0.0, False
    for num, unit in re.findall(r"([0-9.]+)(ms|d|h|m|s)", body):
        found = True
        total += float(num) * {"d": 86400000, "h": 3600000, "m": 60000,
                               "s": 1000, "ms": 1}[unit]
    if not found or re.sub(r"[0-9.]+(ms|d|h|m|s)", "", body):
        raise STError("line %d: bad TIME literal %r" % (line, text))
    return int(round(total))

# --------------------------------------------------------------------------
# Standard function blocks (IEC 61131-3 reference definitions)
# --------------------------------------------------------------------------

FB_TYPES = {
    #  name     inputs                         outputs
    "RS":     ({"S": "BOOL", "R1": "BOOL"},   {"Q1": "BOOL"}),
    "SR":     ({"S1": "BOOL", "R": "BOOL"},   {"Q1": "BOOL"}),
    "R_TRIG": ({"CLK": "BOOL"},               {"Q": "BOOL"}),
    "F_TRIG": ({"CLK": "BOOL"},               {"Q": "BOOL"}),
    "TON":    ({"IN": "BOOL", "PT": "TIME"},  {"Q": "BOOL", "ET": "TIME"}),
    "TOF":    ({"IN": "BOOL", "PT": "TIME"},  {"Q": "BOOL", "ET": "TIME"}),
}
ELEMENTARY = {"BOOL", "TIME", "INT", "DINT", "UINT", "REAL"}
INT_TYPES = {"ANY_INT", "INT", "DINT", "UINT"}
NUM_TYPES = {"ANY_INT", "INT", "DINT", "UINT", "REAL"}
BUILTIN_FUNCS = {
    "INT_TO_REAL": (INT_TYPES, "REAL"),
    "REAL_TO_INT": ({"REAL"}, "INT"),
}


def default_value(typ):
    if typ == "BOOL":
        return False
    if typ == "REAL":
        return 0.0
    return 0


def fb_signature(typ, ast):
    """Return (inputs_dict, outputs_dict, optional_inputs_set) or None if not an FB."""
    if typ in FB_TYPES:
        ins, outs = FB_TYPES[typ]
        return ins, outs, set()
    if typ in ast.function_blocks:
        fb_def = ast.function_blocks[typ]
        ins = {k: v[0] for k, v in fb_def["input"].items()}
        outs = {k: v[0] for k, v in fb_def["output"].items()}
        optional = {k for k, v in fb_def["input"].items() if v[2] is not None}
        return ins, outs, optional
    return None


class FBInstance:
    """State + one execution of a standard FB, IEC reference semantics."""

    def __init__(self, fbtype):
        self.type = fbtype
        ins, outs = FB_TYPES[fbtype]
        self.inp = {k: default_value(t) for k, t in ins.items()}
        self.out = {k: default_value(t) for k, t in outs.items()}
        # internal state
        self.M = False            # edge detectors: IEC says M : BOOL (=FALSE)
        self.state = 0            # timers
        self.prev_in = False
        self.start = 0

    def execute(self, now_ms):
        t, i, o = self.type, self.inp, self.out
        if t == "RS":
            o["Q1"] = (not i["R1"]) and (i["S"] or o["Q1"])
        elif t == "SR":
            o["Q1"] = i["S1"] or ((not i["R"]) and o["Q1"])
        elif t == "R_TRIG":
            o["Q"] = i["CLK"] and not self.M
            self.M = i["CLK"]
        elif t == "F_TRIG":
            o["Q"] = (not i["CLK"]) and (not self.M)
            self.M = not i["CLK"]
        elif t == "TON":
            if self.state == 0 and not self.prev_in and i["IN"]:
                self.state, self.start = 1, now_ms
            elif not i["IN"]:
                o["ET"], self.state = 0, 0
            elif self.state == 1:
                if self.start + i["PT"] <= now_ms:
                    self.state, o["ET"] = 2, i["PT"]
                else:
                    o["ET"] = now_ms - self.start
            o["Q"] = self.state == 2
            self.prev_in = i["IN"]
        elif t == "TOF":
            if self.state == 0 and self.prev_in and not i["IN"]:
                self.state, self.start = 1, now_ms
            elif i["IN"]:
                o["ET"], self.state = 0, 0
            elif self.state == 1:
                if self.start + i["PT"] <= now_ms:
                    self.state, o["ET"] = 2, i["PT"]
                else:
                    o["ET"] = now_ms - self.start
            o["Q"] = self.state == 1 or i["IN"]
            self.prev_in = i["IN"]


class UserFBInstance:
    """State + one execution of a user-defined FUNCTION_BLOCK."""

    def __init__(self, ast, fbtype, seen=()):
        if fbtype in seen:
            raise STError("recursive FUNCTION_BLOCK instantiation involving %s" % fbtype)
        self.type = fbtype
        self.sim = Simulator(ast, program=fbtype, _seen=seen + (fbtype,))
        self.inp = {k: self.sim.vars[k] for k in self.sim.prog["input"]}
        self.out = {k: self.sim.vars[k] for k in self.sim.prog["output"]}

    def execute(self, now_ms):
        for k, v in self.inp.items():
            self.sim.vars[k] = v
        self.sim.now_ms = now_ms
        self.sim._run(self.sim.prog["body"])
        self.sim.scans += 1
        for k in self.out:
            self.out[k] = self.sim.vars[k]

# --------------------------------------------------------------------------
# Parser -> small AST made of tuples
# --------------------------------------------------------------------------
#   expr:  ("lit", type, value) | ("var", name, line) | ("member", inst, pin, line)
#          ("not", e) | ("neg", e) | ("bin", op, a, b) | ("fn", name, [args], line)
#   stmt:  ("assign", name, expr, line) | ("if", [(cond, [stmts])], else_stmts, line)
#          ("call", inst, {pin: (expr, line)}, line)


class Parser:
    def __init__(self, tokens):
        self.t, self.p = tokens, 0
        self.globals = {}          # name -> (type, line, init)
        self.programs = {}         # name -> dict
        self.function_blocks = {}  # name -> dict
        self.instances = []        # (inst, program type)

    # helpers
    def peek(self, k=0):
        return self.t[self.p + k]

    def at(self, val):
        tok = self.peek()
        return tok.val == val and tok.kind in ("kw", "op")

    def take(self, val=None, kind=None):
        tok = self.peek()
        if val is not None and not (tok.val == val and tok.kind in ("kw", "op")):
            raise STError("line %d: expected %r, found %r" % (tok.line, val, tok.val))
        if kind is not None and tok.kind != kind:
            raise STError("line %d: expected %s, found %r" % (tok.line, kind, tok.val))
        self.p += 1
        return tok

    # top level
    def parse(self):
        while self.peek().kind != "eof":
            if self.at("CONFIGURATION"):
                self.configuration()
            elif self.at("PROGRAM"):
                self.pou("PROGRAM", "END_PROGRAM", self.programs)
            elif self.at("FUNCTION_BLOCK"):
                self.pou("FUNCTION_BLOCK", "END_FUNCTION_BLOCK", self.function_blocks)
            else:
                tok = self.peek()
                raise STError("line %d: unexpected %r at top level" % (tok.line, tok.val))
        return self

    def configuration(self):
        self.take("CONFIGURATION")
        self.take(kind="ident")
        while not self.at("END_CONFIGURATION"):
            if self.at("RESOURCE"):
                self.take("RESOURCE")
                self.take(kind="ident")
                self.take("ON")
                self.take(kind="ident")
                while not self.at("END_RESOURCE"):
                    self.resource_item()
                self.take("END_RESOURCE")
            else:
                self.resource_item()
        self.take("END_CONFIGURATION")

    def resource_item(self):
        if self.at("VAR_GLOBAL"):
            self.take("VAR_GLOBAL")
            for name, typ, line, init in self.decls():
                if name in self.globals:
                    raise STError("line %d: duplicate global %s" % (line, name))
                self.globals[name] = (typ, line, init)
        elif self.at("TASK"):
            self.take("TASK")
            self.take(kind="ident")
            self.take("(")
            depth = 1
            while depth:
                tok = self.take()
                if tok.kind == "eof":
                    raise STError("unterminated TASK")
                depth += {"(": 1, ")": -1}.get(tok.val, 0) if tok.kind == "op" else 0
            self.take(";")
        elif self.at("PROGRAM"):
            self.take("PROGRAM")
            inst = self.take(kind="ident").val
            if self.at("WITH"):
                self.take("WITH")
                self.take(kind="ident")
            self.take(":")
            ptype = self.take(kind="ident").val
            self.take(";")
            self.instances.append((inst, ptype))
        else:
            tok = self.peek()
            raise STError("line %d: unexpected %r in configuration" % (tok.line, tok.val))

    def decls(self):
        out = []
        while not self.at("END_VAR"):
            names = [self.take(kind="ident")]
            while self.at(","):
                self.take(",")
                names.append(self.take(kind="ident"))
            self.take(":")
            typ_tok = self.take(kind="ident")
            typ = typ_tok.val.upper() if typ_tok.val.upper() in ELEMENTARY else typ_tok.val
            init = None
            if self.at(":="):
                self.take(":=")
                init = self.expr()
            self.take(";")
            for n in names:
                out.append((n.val, typ, n.line, init))
        self.take("END_VAR")
        return out

    def pou(self, start_kw, end_kw, target_dict):
        self.take(start_kw)
        name = self.take(kind="ident").val
        if name in target_dict:
            raise STError("duplicate %s %s" % (start_kw, name))
        unit = {
            "kind": start_kw,
            "name": name,
            "external": {},
            "input": {},
            "output": {},
            "local": {},
            "constants": set(),
            "body": [],
        }
        while self.peek().val in ("VAR_EXTERNAL", "VAR", "VAR_INPUT", "VAR_OUTPUT"):
            section = self.take().val
            is_const = section == "VAR" and self.at("CONSTANT")
            if is_const:
                self.take("CONSTANT")
            for n, typ, line, init in self.decls():
                if any(n in unit[sec] for sec in ("external", "input", "output", "local")):
                    raise STError("line %d: duplicate declaration %s" % (line, n))
                if is_const and init is None:
                    raise STError("line %d: VAR CONSTANT %s must have an initialiser" % (line, n))
                sec_key = {
                    "VAR_EXTERNAL": "external",
                    "VAR_INPUT": "input",
                    "VAR_OUTPUT": "output",
                    "VAR": "local",
                }[section]
                unit[sec_key][n] = (typ, line, init)
                if is_const:
                    unit["constants"].add(n)
        unit["body"] = self.stmts((end_kw,))
        self.take(end_kw)
        target_dict[name] = unit

    def stmts(self, stops):
        out = []
        while not (self.peek().kind == "kw" and self.peek().val in stops):
            out.append(self.stmt())
        return out

    def stmt(self):
        tok = self.peek()
        if self.at("IF"):
            self.take("IF")
            branches = []
            cond = self.expr()
            self.take("THEN")
            body = self.stmts(("ELSIF", "ELSE", "END_IF"))
            branches.append((cond, body))
            else_body = []
            while self.at("ELSIF"):
                self.take("ELSIF")
                cond = self.expr()
                self.take("THEN")
                branches.append((cond, self.stmts(("ELSIF", "ELSE", "END_IF"))))
            if self.at("ELSE"):
                self.take("ELSE")
                else_body = self.stmts(("END_IF",))
            self.take("END_IF")
            self.take(";")
            return ("if", branches, else_body, tok.line)
        name = self.take(kind="ident").val
        if self.at(":="):
            self.take(":=")
            e = self.expr()
            self.take(";")
            return ("assign", name, e, tok.line)
        if self.at("("):
            self.take("(")
            params = {}
            while not self.at(")"):
                pin = self.take(kind="ident")
                self.take(":=")
                if pin.val in params:
                    raise STError("line %d: pin %s given twice" % (pin.line, pin.val))
                params[pin.val] = (self.expr(), pin.line)
                if not self.at(")"):
                    self.take(",")
            self.take(")")
            self.take(";")
            return ("call", name, params, tok.line)
        raise STError("line %d: expected ':=' or '(' after %s" % (tok.line, name))

    # expressions, IEC precedence:
    # unary (NOT, -, +) > *, / > +, - > <, >, <=, >=, =, <> > AND/& > XOR > OR
    def expr(self):
        a = self.xor_expr()
        while self.at("OR"):
            self.take()
            a = ("bin", "OR", a, self.xor_expr())
        return a

    def xor_expr(self):
        a = self.and_expr()
        while self.at("XOR"):
            self.take()
            a = ("bin", "XOR", a, self.and_expr())
        return a

    def and_expr(self):
        a = self.cmp_expr()
        while self.at("AND") or self.at("&"):
            self.take()
            a = ("bin", "AND", a, self.cmp_expr())
        return a

    def cmp_expr(self):
        a = self.add_expr()
        while self.peek().kind == "op" and self.peek().val in ("<", ">", "<=", ">=", "=", "<>"):
            op = self.take().val
            a = ("bin", op, a, self.add_expr())
        return a

    def add_expr(self):
        a = self.mul_expr()
        while self.peek().kind == "op" and self.peek().val in ("+", "-"):
            op = self.take().val
            a = ("bin", op, a, self.mul_expr())
        return a

    def mul_expr(self):
        a = self.unary()
        while self.peek().kind == "op" and self.peek().val in ("*", "/"):
            op = self.take().val
            a = ("bin", op, a, self.unary())
        return a

    def unary(self):
        if self.at("NOT"):
            self.take()
            return ("not", self.unary())
        if self.at("-"):
            self.take()
            return ("neg", self.unary())
        if self.at("+"):
            self.take()
            return self.unary()
        return self.primary()

    def primary(self):
        tok = self.peek()
        if self.at("("):
            self.take("(")
            e = self.expr()
            self.take(")")
            return e
        if self.at("TRUE") or self.at("FALSE"):
            self.take()
            return ("lit", "BOOL", tok.val == "TRUE")
        if tok.kind == "time":
            self.take()
            return ("lit", "TIME", parse_time(tok.val, tok.line))
        if tok.kind == "number":
            self.take()
            raw = tok.val.replace("_", "")
            if "." in raw:
                return ("lit", "REAL", float(raw))
            return ("lit", "ANY_INT", int(raw))
        if tok.kind == "ident":
            self.take()
            if self.at("("):
                self.take("(")
                args = []
                while not self.at(")"):
                    args.append(self.expr())
                    if not self.at(")"):
                        self.take(",")
                self.take(")")
                return ("fn", tok.val.upper(), args, tok.line)
            if self.at("."):
                self.take(".")
                pin = self.take(kind="ident").val
                return ("member", tok.val, pin, tok.line)
            return ("var", tok.val, tok.line)
        raise STError("line %d: unexpected %r in expression" % (tok.line, tok.val))

# --------------------------------------------------------------------------
# Static checks
# --------------------------------------------------------------------------


class Report:
    def __init__(self):
        self.items = []

    def add(self, level, line, msg):
        self.items.append((level, line, msg))

    def count(self, level):
        return sum(1 for i in self.items if i[0] == level)

    def text(self):
        order = {"ERROR": 0, "WARNING": 1, "INFO": 2}
        rows = sorted(self.items, key=lambda i: (order[i[0]], i[1]))
        return "\n".join("%-7s line %3d: %s" % r for r in rows)


def is_physical_input(name, extra_inputs):
    # *_inN = Opta input, sim_* = switch of the OpenPLC plant model
    # (03_plc_programa/openplc), set by hand in the simulator
    return (bool(re.search(r"_in[0-9]+$", name)) or name.startswith("sim_")
            or name in extra_inputs)


def assigned_names(stmts, out=None):
    """Names assigned anywhere in a statement list (all IF branches)."""
    out = set() if out is None else out
    for s in stmts:
        if s[0] == "assign":
            out.add(s[1])
        elif s[0] == "if":
            for _, body in s[1]:
                assigned_names(body, out)
            assigned_names(s[2], out)
    return out


def check_assign_type(rep, target, ttype, etype, line):
    if etype == "?" or ttype == "?":
        return
    if etype == "ANY_INT" and ttype == "TIME":
        rep.add("ERROR", line, "%s: TIME expected, got untyped integer "
                "(IEC needs a TIME literal such as T#3s)" % target)
    elif etype != ttype and not (etype in INT_TYPES and ttype in ("INT", "DINT", "UINT")):
        rep.add("ERROR", line, "%s: type %s expected, got %s" % (target, ttype, etype))


def const_expr_type(rep, e, line):
    k = e[0]
    if k == "lit":
        return e[1]
    if k == "not":
        t = const_expr_type(rep, e[1], line)
        if t not in ("BOOL", "?"):
            rep.add("ERROR", line, "NOT applied to %s" % t)
        return "BOOL"
    if k == "neg":
        t = const_expr_type(rep, e[1], line)
        if t != "?" and t not in NUM_TYPES:
            rep.add("ERROR", line, "unary '-' applied to %s" % t)
        return "INT" if t == "ANY_INT" else t
    rep.add("ERROR", line, "non-constant expression in VAR_GLOBAL initialiser")
    return "?"


def lint(ast, extra_inputs=(), plant_programs=()):
    """plant_programs: PROGRAMs that model the machine (OpenPLC simulation);
    they are expected to write the physical inputs."""
    rep = Report()
    g = ast.globals
    # globals written by each PROGRAM, so that a global written by one
    # program and read by another is not reported as "never written"
    written_by = {name: assigned_names(p["body"]) for name, p in ast.programs.items()}

    # Check VAR_GLOBAL types and initialisers
    for gname, ginfo in g.items():
        gtyp, gline = ginfo[0], ginfo[1]
        ginit = ginfo[2] if len(ginfo) > 2 else None
        if gtyp not in ELEMENTARY:
            rep.add("ERROR", gline, "VAR_GLOBAL %s: unknown type %s" % (gname, gtyp))
        elif ginit is not None:
            check_assign_type(rep, gname, gtyp, const_expr_type(rep, ginit, gline), gline)

    # Check recursive user FUNCTION_BLOCK definitions
    def check_fb_cycle(fb_name, stack):
        if fb_name in stack:
            rep.add("ERROR", 0, "recursive FUNCTION_BLOCK dependency: %s"
                    % " -> ".join(stack + (fb_name,)))
            return
        fb_def = ast.function_blocks.get(fb_name)
        if not fb_def:
            return
        for sec in ("input", "output", "local"):
            for _, (typ, _, _) in fb_def[sec].items():
                if typ in ast.function_blocks:
                    check_fb_cycle(typ, stack + (fb_name,))

    for fb_name in ast.function_blocks:
        check_fb_cycle(fb_name, ())

    for inst, ptype in ast.instances:
        if ptype not in ast.programs:
            rep.add("ERROR", 0, "program instance %s of unknown type %s" % (inst, ptype))

    pous = list(ast.programs.values()) + list(ast.function_blocks.values())
    for prog in pous:
        pname = prog["name"]
        is_fb = prog.get("kind") == "FUNCTION_BLOCK"
        if not is_fb and pname not in [p for _, p in ast.instances]:
            rep.add("WARNING", 0, "PROGRAM %s is never instantiated in a RESOURCE" % pname)

        ext = prog["external"]
        inp = prog.get("input", {})
        outp = prog.get("output", {})
        loc = prog["local"]
        all_local = {}
        for sec in (inp, outp, loc):
            all_local.update(sec)

        for n, (typ, line, _) in ext.items():
            if n not in g:
                rep.add("ERROR", line, "VAR_EXTERNAL %s has no VAR_GLOBAL" % n)
            elif g[n][0] != typ:
                rep.add("ERROR", line, "VAR_EXTERNAL %s is %s but global is %s" % (n, typ, g[n][0]))

        for n, (typ, line, init) in all_local.items():
            if typ not in ELEMENTARY and fb_signature(typ, ast) is None:
                rep.add("ERROR", line, "%s: unknown type %s" % (n, typ))

        def vtype(name):
            if name in all_local:
                return all_local[name][0]
            if name in ext:
                return ext[name][0]
            return None

        reads, writes, calls, used_pins = {}, {}, {}, set()

        def expr_type(e):
            k = e[0]
            if k == "lit":
                return e[1]
            if k == "var":
                t = vtype(e[1])
                if t is None:
                    rep.add("ERROR", e[2], "undeclared variable %s" % e[1])
                    return "?"
                if fb_signature(t, ast) is not None:
                    rep.add("ERROR", e[2], "FB instance %s used as a value" % e[1])
                    return "?"
                reads.setdefault(e[1], []).append(e[2])
                return t
            if k == "member":
                t = vtype(e[1])
                sig = fb_signature(t, ast) if t is not None else None
                if sig is None:
                    rep.add("ERROR", e[3], "%s is not a function block instance" % e[1])
                    return "?"
                outs = sig[1]
                if e[2] not in outs:
                    rep.add("ERROR", e[3], "%s (%s) has no output %s" % (e[1], t, e[2]))
                    return "?"
                if e[1] not in calls:
                    rep.add("WARNING", e[3], "%s.%s read before %s is called" % (e[1], e[2], e[1]))
                used_pins.add((e[1], e[2]))
                return outs[e[2]]
            if k == "fn":
                fname, args, line = e[1], e[2], e[3]
                if fname not in BUILTIN_FUNCS:
                    rep.add("ERROR", line, "unknown function %s" % fname)
                    return "?"
                allowed_in, ret_type = BUILTIN_FUNCS[fname]
                if len(args) != 1:
                    rep.add("ERROR", line, "%s expects 1 argument, got %d" % (fname, len(args)))
                    return ret_type
                at = expr_type(args[0])
                if at != "?" and at not in allowed_in:
                    rep.add("ERROR", line, "%s argument has incompatible type %s" % (fname, at))
                return ret_type
            if k == "not":
                t = expr_type(e[1])
                if t not in ("BOOL", "?"):
                    rep.add("ERROR", 0, "NOT applied to %s" % t)
                return "BOOL"
            if k == "neg":
                t = expr_type(e[1])
                if t != "?" and t not in NUM_TYPES:
                    rep.add("ERROR", 0, "unary '-' applied to %s" % t)
                return "INT" if t == "ANY_INT" else t
            if k == "bin":
                op = e[1]
                ta, tb = expr_type(e[2]), expr_type(e[3])
                if op in ("AND", "OR", "XOR"):
                    for tt in (ta, tb):
                        if tt not in ("BOOL", "?"):
                            rep.add("ERROR", 0, "%s applied to %s" % (op, tt))
                    return "BOOL"
                if op in ("+", "-", "*", "/"):
                    for tt in (ta, tb):
                        if tt != "?" and tt not in NUM_TYPES:
                            rep.add("ERROR", 0, "%s applied to %s" % (op, tt))
                    if "?" in (ta, tb):
                        return "?"
                    if "REAL" in (ta, tb):
                        if ta != "REAL" or tb != "REAL":
                            rep.add("ERROR", 0, "mixed integer/REAL in %s without conversion" % op)
                        return "REAL"
                    return "INT"
                if op in ("<", ">", "<=", ">=", "=", "<>"):
                    for tt in (ta, tb):
                        if tt != "?" and tt not in NUM_TYPES and tt != "BOOL":
                            rep.add("ERROR", 0, "%s applied to %s" % (op, tt))
                    if ta != "?" and tb != "?":
                        if ("REAL" in (ta, tb)) and (ta != "REAL" or tb != "REAL"):
                            rep.add("ERROR", 0, "mixed integer/REAL in comparison %s" % op)
                    return "BOOL"
            raise AssertionError(e)

        for n, (typ, line, init) in all_local.items():
            if init is not None:
                check_assign_type(rep, n, typ, expr_type(init), line)

        def walk(stmts, depth_cond):
            for s in stmts:
                if s[0] == "assign":
                    _, name, e, line = s
                    t = vtype(name)
                    et = expr_type(e)
                    if t is None:
                        rep.add("ERROR", line, "assignment to undeclared %s" % name)
                        continue
                    if fb_signature(t, ast) is not None:
                        rep.add("ERROR", line, "assignment to FB instance %s" % name)
                        continue
                    if name in prog.get("constants", ()):
                        rep.add("ERROR", line, "assignment to VAR CONSTANT %s" % name)
                    if name in inp:
                        rep.add("WARNING", line, "function block writes its VAR_INPUT %s" % name)
                    check_assign_type(rep, name, t, et, line)
                    writes.setdefault(name, []).append((line, depth_cond))
                elif s[0] == "if":
                    for cond, body in s[1]:
                        ct = expr_type(cond)
                        if ct not in ("BOOL", "?"):
                            rep.add("ERROR", s[3], "IF condition is %s" % ct)
                        walk(body, True)
                    walk(s[2], True)
                elif s[0] == "call":
                    _, inst, params, line = s
                    t = vtype(inst)
                    sig = fb_signature(t, ast) if t is not None else None
                    if sig is None:
                        rep.add("ERROR", line, "%s is not a function block instance" % inst)
                        continue
                    if inst in calls:
                        rep.add("WARNING", line, "FB instance %s called more than once "
                                "(first call line %d)" % (inst, calls[inst]))
                    calls.setdefault(inst, line)
                    ins, _, optional_ins = sig
                    for pin, (e, pline) in params.items():
                        if pin not in ins:
                            rep.add("ERROR", pline, "%s (%s) has no input %s" % (inst, t, pin))
                            continue
                        check_assign_type(rep, "%s.%s" % (inst, pin), ins[pin], expr_type(e), pline)
                    for pin in ins:
                        if pin not in params and pin not in optional_ins:
                            rep.add("WARNING", line, "%s.%s left unconnected" % (inst, pin))

        walk(prog["body"], False)

        # per-variable checks
        for n, (typ, line, _) in list(ext.items()) + list(all_local.items()):
            sig = fb_signature(typ, ast)
            if sig is not None:
                if n not in calls:
                    rep.add("WARNING", line, "FB instance %s declared but never called" % n)
                else:
                    for pin in sig[1]:
                        if (n, pin) not in used_pins:
                            rep.add("INFO", calls[n], "%s.%s output not used" % (n, pin))
                continue
            r, w = reads.get(n, []), writes.get(n, [])
            if not r and not w:
                rep.add("WARNING", line, "%s declared but never used" % n)
            written_elsewhere = any(n in names for other, names in written_by.items()
                                    if other != pname)
            if is_physical_input(n, extra_inputs):
                if w and pname not in plant_programs:
                    rep.add("WARNING", w[0][0], "program writes physical input %s" % n)
            else:
                if r and not w and n in ext and not written_elsewhere:
                    rep.add("WARNING", line, "%s is read but never written by the program "
                            "and is not a known input: it must be mapped to hardware "
                            "or it stays FALSE" % n)
            unconditional = [l for l, cond in w if not cond]
            if len(unconditional) > 1:
                rep.add("WARNING", unconditional[1], "%s assigned unconditionally in more "
                        "than one place (double coil): lines %s"
                        % (n, ", ".join(map(str, unconditional))))
            elif unconditional and len(w) > 1:
                rep.add("WARNING", unconditional[0], "%s has a plain coil and also "
                        "set/reset coils elsewhere" % n)
            if r and w:
                first_w = min(l for l, _ in w)
                early = [l for l in r if l < first_w]
                if early:
                    rep.add("INFO", early[0], "%s is read (line %d) before it is written in "
                            "this scan (line %d): it uses the previous scan's value"
                            % (n, early[0], first_w))

    if ast.programs:
        used_ext = set()
        for prog in ast.programs.values():
            used_ext.update(prog["external"].keys())
        for n in g:
            if n not in used_ext:
                rep.add("WARNING", g[n][1], "global %s not used by any program" % n)
    return rep

# --------------------------------------------------------------------------
# Simulator
# --------------------------------------------------------------------------


class Simulator:
    """Run one PROGRAM or FUNCTION_BLOCK scan by scan. Variables live in self.vars."""

    def __init__(self, ast, program=None, _seen=()):
        self.ast = ast
        if program is None:
            if ast.instances:
                program = ast.instances[0][1]
            elif ast.programs:
                program = next(iter(ast.programs))
            else:
                program = next(iter(ast.function_blocks))
        self.prog = ast.programs.get(program) or ast.function_blocks[program]
        self.vars, self.fbs = {}, {}

        for n, (typ, _, init) in self.prog["external"].items():
            g_init = None
            if n in ast.globals and len(ast.globals[n]) > 2:
                g_init = ast.globals[n][2]
            eff_init = init if init is not None else g_init
            self.vars[n] = self._eval(eff_init) if eff_init is not None else default_value(typ)

        decls = (
            list(self.prog.get("input", {}).items())
            + list(self.prog.get("output", {}).items())
            + list(self.prog["local"].items())
        )
        for n, (typ, _, init) in decls:
            if typ in FB_TYPES:
                self.fbs[n] = FBInstance(typ)
            elif typ in ast.function_blocks:
                self.fbs[n] = UserFBInstance(ast, typ, seen=_seen)
            else:
                self.vars[n] = self._eval(init) if init is not None else default_value(typ)
        self.now_ms = 0
        self.scans = 0

    def _eval(self, e):
        k = e[0]
        if k == "lit":
            return e[2]
        if k == "var":
            return self.vars[e[1]]
        if k == "member":
            return self.fbs[e[1]].out[e[2]]
        if k == "fn":
            fname, args = e[1], e[2]
            if fname == "INT_TO_REAL":
                return float(self._eval(args[0]))
            if fname == "REAL_TO_INT":
                return int(round(float(self._eval(args[0]))))
            raise AssertionError("unknown fn %s" % fname)
        if k == "not":
            return not self._eval(e[1])
        if k == "neg":
            return -self._eval(e[1])
        if k == "bin":
            op = e[1]
            a, b = self._eval(e[2]), self._eval(e[3])
            if op == "AND":
                return bool(a) and bool(b)
            if op == "OR":
                return bool(a) or bool(b)
            if op == "XOR":
                return bool(a) != bool(b)
            if op == "+":
                return a + b
            if op == "-":
                return a - b
            if op == "*":
                return a * b
            if op == "/":
                return a / b
            if op == "<":
                return a < b
            if op == ">":
                return a > b
            if op == "<=":
                return a <= b
            if op == ">=":
                return a >= b
            if op == "=":
                return a == b
            if op == "<>":
                return a != b
        raise AssertionError(e)

    def _run(self, stmts):
        for s in stmts:
            if s[0] == "assign":
                self.vars[s[1]] = self._eval(s[2])
            elif s[0] == "if":
                for cond, body in s[1]:
                    if self._eval(cond):
                        self._run(body)
                        break
                else:
                    self._run(s[2])
            elif s[0] == "call":
                fb = self.fbs[s[1]]
                for pin, (e, _) in s[2].items():
                    fb.inp[pin] = self._eval(e)
                fb.execute(self.now_ms)

    def scan(self, dt_ms=10, **inputs):
        """Set inputs, advance the clock by dt_ms, execute one scan."""
        for k, v in inputs.items():
            if k not in self.vars:
                raise KeyError(k)
            self.vars[k] = v
        self.now_ms += dt_ms
        self._run(self.prog["body"])
        self.scans += 1
        return self

    def run_for(self, ms, dt_ms=10, **inputs):
        for _ in range(max(1, ms // dt_ms)):
            self.scan(dt_ms, **inputs)
        return self

    def __getitem__(self, name):
        return self.vars[name]


def load(path):
    """Load and parse one ST file path or a sequence of ST file paths."""
    if isinstance(path, (list, tuple)):
        chunks = []
        for p in path:
            with open(p, encoding="utf-8") as f:
                chunks.append(f.read())
        src = "\n\n".join(chunks)
    else:
        with open(path, encoding="utf-8") as f:
            src = f.read()
    return Parser(tokenize(src)).parse()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("files", nargs="+", help="ST file(s) to parse and lint together")
    ap.add_argument("--strict", action="store_true", help="treat warnings as errors")
    ap.add_argument("--input", action="append", default=["reset"],
                    help="extra variable names that are physical inputs (default: reset)")
    ap.add_argument("--plant", action="append", default=[],
                    help="PROGRAM that models the machine and may write physical inputs")
    a = ap.parse_args(argv)
    try:
        ast = load(a.files if len(a.files) > 1 else a.files[0])
    except STError as e:
        print("ERROR   parse: %s" % e)
        return 2
    print("parse: OK (%d globals, %d program(s), %d fb(s), %d instance(s))"
          % (len(ast.globals), len(ast.programs), len(ast.function_blocks), len(ast.instances)))
    rep = lint(ast, a.input, a.plant)
    if rep.items:
        print(rep.text())
    print("lint: %d error(s), %d warning(s), %d info"
          % (rep.count("ERROR"), rep.count("WARNING"), rep.count("INFO")))
    if rep.count("ERROR") or (a.strict and rep.count("WARNING")):
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
