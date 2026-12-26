#!/usr/bin/python3
#
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# SPDX-License-Identifier: Zlib
#
"""Checks OUT of the boot loader's and the SBI's Makefiles.

clean removes files by names made from OUT, so both Makefiles must stop before
they do anything when OUT is empty or has a space, a tab or a newline, however
OUT reaches them: on the command line, from the environment, or from a make
that runs them.  make itself drops the blanks before a value given on a command
line, which leaves a good OUT.

Nothing is removed: a stand-in for rm, first in PATH, only records what it is
asked to remove.

    /usr/bin/python3 tests/mp1-out-host-test.py WORKDIR

WORKDIR is made if it is missing.  The last line is PASS or FAIL; the status is
0 or 1, and 2 when the test cannot run.
"""

import os
import subprocess
import sys
import tempfile
from pathlib import Path

LOADER = Path(__file__).resolve().parents[1]
DIRECTORIES = (LOADER, LOADER.parent / "mp1-sbi")
REFUSAL = "OUT must be one path without spaces"

# The Makefiles that run the two: one gives OUT in the environment, one on the
# command line of the make it runs, and one gives what it was given itself.
PARENTS = {
    "export": "export OUT := $(VALUE)\nrun:\n\t$(MAKE) -C $(DIR) $(GOAL)\n",
    "pass": "run:\n\t$(MAKE) -C $(DIR) $(GOAL) OUT=\"$$VALUE\"\n",
    "plain": "run:\n\t$(MAKE) -C $(DIR) $(GOAL)\n",
}

# The sources that put OUT on a command line, where make drops its first blanks.
COMMAND_LINE = ("command line", "make -C", "parent's OUT=", "parent's command line")
SOURCES = COMMAND_LINE + ("environment", "parent's export")

CHECKS = [0]
FAILURES = []


def check(condition, message):
    CHECKS[0] += 1
    if not condition:
        FAILURES.append(message)
        print("FAIL: %s" % message)


def run_make(work, source, value, directory, goal, extra=()):
    """Runs make of the goal in the directory with OUT from the source, and
    returns its result and what it asked rm to remove."""
    log = work / "rm.log"
    log.write_text("")
    # What an outer make put there would set OUT itself.
    environment = {name: given for name, given in os.environ.items()
                   if name not in ("MAKEFLAGS", "MFLAGS", "MAKEOVERRIDES", "MAKELEVEL", "OUT")}
    environment["PATH"] = "%s:%s" % (work / "bin", environment.get("PATH", "/usr/bin:/bin"))
    environment["RM_LOG"] = str(log)
    parent = ["make", "--no-print-directory", "-f"]
    cwd = directory
    if source == "command line":
        command = ["make", goal, "OUT=" + value]
    elif source == "make -C":
        command = ["make", "-C", str(directory), goal, "OUT=" + value]
        cwd = work
    elif source == "environment":
        command = ["make", goal]
        environment["OUT"] = value
    else:
        cwd = work
        name = {"parent's export": "export", "parent's OUT=": "pass", "parent's command line": "plain"}[source]
        command = parent + [str(work / (name + ".mk")), "run", "DIR=%s" % directory, "GOAL=" + goal]
        if name == "plain":
            command.append("OUT=" + value)
        else:
            environment["VALUE"] = value
    result = subprocess.run(command + list(extra), cwd=cwd, env=environment, capture_output=True,
                            text=True, timeout=300)
    removed = [line for line in log.read_text().split("\n") if line and line != "-f"]
    return result, removed


def expect(work, source, value, base, directory, goal, extra=()):
    """Expects make to refuse this OUT, or to remove only files under base when
    make is left with base itself."""
    result, removed = run_make(work, source, value, directory, goal, extra)
    what = "%s in %s with OUT=%r from %s" % (" ".join((goal,) + tuple(extra)), directory.name,
                                             value.replace(str(work), ""), source)
    seen = value.lstrip() if source in COMMAND_LINE else value
    if seen == str(base):
        check(result.returncode == 0, "%s: status %d: %s" % (what, result.returncode, result.stderr))
        if goal == "clean":
            check(removed and all(name.startswith(str(base) + "/") for name in removed),
                  "%s: removes %s" % (what, removed[:3]))
    else:
        check(result.returncode != 0, "%s is not refused" % what)
        check(REFUSAL in result.stderr, "%s: %s" % (what, result.stderr))
        check(not removed, "%s: asks rm to remove %s" % (what, removed[:3]))


def main():
    if len(sys.argv) != 2:
        print("usage: %s WORKDIR" % sys.argv[0], file=sys.stderr)
        return 2
    top = Path(sys.argv[1]).resolve()
    top.mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix="run-", dir=top))
    if len(str(work).split()) != 1:
        print("the test needs a path without spaces", file=sys.stderr)
        return 2

    (work / "bin").mkdir()
    (work / "bin/rm").write_text("#!/bin/sh\nfor name; do printf '%s\\n' \"$name\"; done >>\"$RM_LOG\"\n")
    (work / "bin/rm").chmod(0o755)
    for name, text in PARENTS.items():
        (work / (name + ".mk")).write_text(text)

    base = work / "out"
    other = work / "other"
    values = [str(base),
              "%s " % base, "%s\t" % base, "%s\n" % base,
              " %s" % base, "\t%s" % base, "\n%s" % base,
              "%s %s" % (base, other), "%s\t%s" % (base, other), "%s\n%s" % (base, other),
              " ", "\t", ""]
    for directory in DIRECTORIES:
        for source in SOURCES:
            for value in values:
                expect(work, source, value, base, directory, "clean")

        # The other goals stop as well, before they run anything (-n).
        goals = ["all", "check"]
        if directory == LOADER:
            goals += ["card", "hello-card"]
        for goal in goals:
            extra = ("-n", "KERNEL=%s" % (work / "kernel")) if goal == "card" else ("-n",)
            for value in ("%s " % base, ""):
                expect(work, "environment", value, base, directory, goal, extra)

    print("%d checks in %s" % (CHECKS[0], work))
    if FAILURES:
        print("FAIL: %d checks failed" % len(FAILURES))
        return 1
    print("PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
