#!/usr/bin/env python3
"""
openplc_project.py - read an OpenPLC Editor v4 project folder and check or
simulate it with st_check.py.

An OpenPLC Editor v4 project is a folder with project.json (global
variables, tasks, program instances) and one file per POU in
pous/programs/*.st. This script turns it into one ST text (CONFIGURATION +
the PROGRAMs), parses and lints it with st_check.py, and can run several
program instances together, scan by scan, sharing the global variables,
in the order the instances are listed (as the OpenPLC runtime does).

    python3 tools/openplc_project.py --strict sim/openplc/conveyor_plant

Only the Python standard library is used.
"""

import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import st_check  # noqa: E402

PLANT_PROGRAMS = ("plant",)


def read_project(path):
    with open(os.path.join(path, "project.json"), encoding="utf-8") as f:
        return json.load(f)


def program_files(path):
    d = os.path.join(path, "pous", "programs")
    return sorted(os.path.join(d, n) for n in os.listdir(d) if n.endswith(".st"))


def to_st(path, swap=None):
    """Whole project as one ST text. swap = {old_program: new_program}
    changes which PROGRAM an instance runs."""
    swap = swap or {}
    proj = read_project(path)
    res = proj["data"]["configuration"]["resource"]
    lines = ["CONFIGURATION Config0", "  RESOURCE Res0 ON PLC", "    VAR_GLOBAL"]
    for v in res["globalVariables"]:
        if v["type"]["definition"] != "base-type":
            raise st_check.STError("global %s: only base types are supported" % v["name"])
        init = v.get("initialValue")
        lines.append("      %s : %s%s;" % (v["name"], v["type"]["value"],
                                          " := %s" % init if init not in (None, "") else ""))
    lines.append("    END_VAR")
    for t in res["tasks"]:
        lines.append("    TASK %s(INTERVAL := %s, PRIORITY := %d);"
                     % (t["name"], t["interval"], t["priority"]))
    for i in res["instances"]:
        lines.append("    PROGRAM %s WITH %s : %s;"
                     % (i["name"], i["task"], swap.get(i["program"], i["program"])))
    lines += ["  END_RESOURCE", "END_CONFIGURATION", ""]
    used = {swap.get(i["program"], i["program"]) for i in res["instances"]}
    for fpath in program_files(path):
        with open(fpath, encoding="utf-8") as f:
            text = f.read()
        name = os.path.splitext(os.path.basename(fpath))[0]
        if name in used:
            lines.append(text)
    return "\n".join(lines)


def load(path, swap=None):
    return st_check.Parser(st_check.tokenize(to_st(path, swap))).parse()


def task_interval_ms(path):
    res = read_project(path)["data"]["configuration"]["resource"]
    return st_check.parse_time(res["tasks"][0]["interval"], 0)


def _const(e):
    """Value of a constant initialiser: literal, NOT literal or -literal."""
    if e[0] == "lit":
        return e[2]
    if e[0] == "not":
        return not _const(e[1])
    if e[0] == "neg":
        return -_const(e[1])
    raise st_check.STError("non-constant initialiser")


class Plant:
    """All program instances of the project, run together scan by scan."""

    def __init__(self, path, swap=None):
        self.ast = load(path, swap)
        self.dt_ms = task_interval_ms(path)
        self.g = {}
        for n, (typ, _, init) in self.ast.globals.items():
            self.g[n] = _const(init) if init is not None else st_check.default_value(typ)
        self.progs = [(inst, st_check.Simulator(self.ast, program=p))
                      for inst, p in self.ast.instances]
        self.now_ms = 0

    def scan(self, **inputs):
        for k, v in inputs.items():
            if k not in self.g:
                raise KeyError(k)
            self.g[k] = v
        for _, sim in self.progs:
            ext = sim.prog["external"]
            for n in ext:
                sim.vars[n] = self.g[n]
            sim.scan(self.dt_ms)
            for n in ext:
                self.g[n] = sim.vars[n]
        self.now_ms += self.dt_ms
        return self

    def run_for(self, ms, **inputs):
        for _ in range(max(1, int(ms // self.dt_ms))):
            self.scan(**inputs)
        return self

    def local(self, instance, name):
        return dict(self.progs)[instance].vars[name]

    def __getitem__(self, name):
        return self.g[name]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("project", help="OpenPLC Editor v4 project folder")
    ap.add_argument("--strict", action="store_true", help="treat warnings as errors")
    ap.add_argument("--swap", action="append", default=[],
                    help="OLD=NEW: run PROGRAM NEW in the instance of OLD")
    a = ap.parse_args(argv)
    swap = dict(s.split("=", 1) for s in a.swap)
    try:
        ast = load(a.project, swap)
    except (st_check.STError, OSError, ValueError, KeyError) as e:
        print("ERROR   parse: %s" % e)
        return 2
    print("parse: OK (%d globals, %d program(s), %d instance(s): %s)"
          % (len(ast.globals), len(ast.programs), len(ast.instances),
             ", ".join("%s : %s" % i for i in ast.instances)))
    rep = st_check.lint(ast, ("reset_btn",), PLANT_PROGRAMS)
    if rep.items:
        print(rep.text())
    print("lint: %d error(s), %d warning(s), %d info"
          % (rep.count("ERROR"), rep.count("WARNING"), rep.count("INFO")))
    if rep.count("ERROR") or (a.strict and rep.count("WARNING")):
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
