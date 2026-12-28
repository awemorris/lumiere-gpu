#!/usr/bin/env python3
# ==============================================================================
# Lumiere GPU build option check
# Copyright (C) 2026 Awe Morris
# SPDX-License-Identifier: Zlib
# ==============================================================================
"""Compares the option table of mk/options.py with the sources that name the
same options.  Exit status 1 on any difference, 0 when they agree.

  1  the CONFIG_ names of the Makefile, the configurations and the firmware
  2  what the Makefile writes into include/atg_config.vh
  3  the parameters of atg_top and the macros the RTL reads
  4  the capability bits of the specification, the RTL and the C headers
  5  the parameter catalog of spec/atg3.md
  6  the values and dependencies of the configurations
  7  config.mk.template

A difference listed in options.KNOWN is passed; a listed one that is not found
any more fails, so that the list is kept.

  mk/check-options.py [--root DIR]
"""

import concurrent.futures
import fnmatch
import glob
import os
import re
import subprocess
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import options  # noqa: E402

HEADER = "include/atg_config.vh"
FIRMWARE_HEADER = "fw/atg3/ghci_v003.h"
DRIVER_HEADER = "include/ghci_regs.h"
GHCI_SPEC = "spec/ghci-1.1.md"
ATG3_SPEC = "spec/atg3.md"
XCKU5P_TOP = "boards/atg1-pcie-dgpu-xcku5p/atg_xcku5p_top.v"
BASE_PRESETS = ("config/base/atg3-gfx-asic.mk",
                "config/base/atg3-compute-asic.mk")


class Checker:
    def __init__(self, root):
        self.root = root
        self.errors = []
        self.used = set()

    def path(self, name):
        return os.path.join(self.root, name)

    def read(self, name):
        with open(self.path(name), "r", encoding="utf-8",
                  errors="replace") as stream:
            return stream.read()

    def files(self, pattern):
        found = glob.glob(self.path(pattern), recursive=True)
        return sorted(os.path.relpath(name, self.root) for name in found
                      if os.path.isfile(name))

    def error(self, message):
        self.errors.append(message)

    def known(self, check, **fields):
        """True when options.KNOWN lists this difference."""
        for index, entry in enumerate(options.KNOWN):
            if entry["check"] != check:
                continue
            if all(entry.get(name) == value
                   for name, value in fields.items()):
                self.used.add(index)
                return True
        return False

    def differ(self, message, check, **fields):
        if not self.known(check, **fields):
            self.error(message)

    # ------------------------------------------------------------- 1: names

    def check_names(self):
        names = ["Makefile", options.TEMPLATE_FILE]
        names += self.files(options.PRESET_DIR + "/**/*.mk")
        names += [name for name in self.files("fw/**/*")
                  if name.endswith((".c", ".h", ".S", ".py", ".sh", ".ld",
                                    "Makefile"))]
        for name in names:
            for number, line in enumerate(self.read(name).split("\n"), 1):
                for found in re.findall(r"\bCONFIG_[A-Z0-9_]+\b", line):
                    if (found not in options.BY_KEY
                            and found not in options.RENAMED
                            and found not in options.NOT_OPTIONS
                            and not found.endswith("_")):
                        self.error("%s:%d: %s is not in the table of "
                                   "mk/options.py" % (name, number, found))
        makefile = self.read("Makefile")
        for entry in options.OPTIONS:
            if entry["type"] == "derived" or entry["spec_only"]:
                continue
            if not re.search(r"\b%s\b" % entry["key"], makefile):
                self.error("Makefile: %s of mk/options.py is not named"
                           % entry["key"])

    # ---------------------------------------------------------- 2: Makefile

    def check_defaults(self):
        text = self.read("Makefile")
        variables = dict(re.findall(r"^(\w+)\s*:?=\s*(.*?)\s*$", text, re.M))
        lines = text.split("\n")
        for number, line in enumerate(lines, 1):
            match = re.match(r"(CONFIG_\w+)\s*\?=\s*(.*?)\s*$", line)
            if not match:
                continue
            key, value = match.groups()
            entry = options.BY_KEY.get(key)
            if entry is None:
                continue
            reference = re.fullmatch(r"\$\((\w+)\)", value)
            if reference and reference.group(1) in variables:
                value = variables[reference.group(1)]
            expected = (options.follow_expression(entry) if entry["follows"]
                        else entry["default"])
            if value != expected:
                self.error("Makefile:%d: %s defaults to %s, the table says %s"
                           % (number, key, value, expected))

    def header(self, settings):
        """{macro: value} of the header the Makefile would write."""
        environment = {name: value for name, value in os.environ.items()
                       if not name.startswith("CONFIG_")
                       and name not in ("MAKEFLAGS", "MFLAGS", "MAKELEVEL",
                                        "CFG")}
        command = ["make", "-s", "-n", "-B", HEADER,
                   "CFG=./" + options.TEMPLATE_FILE]
        command += ["%s=%s" % item for item in settings.items()]
        result = subprocess.run(command, cwd=self.root, env=environment,
                                capture_output=True, text=True, timeout=60)
        if result.returncode:
            raise RuntimeError("%s: %s" % (" ".join(command), result.stderr))
        macros = {}
        for line in result.stdout.split("\n"):
            match = re.match(r'echo "(.*)" >>? %s$' % re.escape(HEADER), line)
            if not match:
                continue
            text = match.group(1).replace("\\`", "`")
            define = re.match(r"`define (CFG_\w+) (.*)", text)
            if define and define.group(1) != "CFG_USE_PRESET_DEFAULTS":
                macros[define.group(1)] = define.group(2)
        return macros

    @staticmethod
    def expected_macro(entry, value):
        form = entry["form"]
        if form == "selects":
            return "1" if value == entry["on"] else "0"
        if form == "flag1":
            return "1" if value == "1" else None
        if form == "ifndef0":
            if entry["key"] == options.PLATFORM:
                return "1" if value == "asic" else "0"
            return "1" if value == "1" else "0"
        if form == "nondefault":
            default = options.default_of(entry, options.effective({}))
            return None if value == default else value
        return value

    def check_header(self):
        jobs = []
        for entry in options.OPTIONS:
            if entry["cfg"] is None or entry["spec_only"]:
                continue
            values = entry["choices"]
            low, high = values[0], values[-1]
            jobs.append((entry, low, high))

        def run(job):
            entry, low, high = job
            settings = dict(entry["probe"])
            first = self.header(dict(settings, **{entry["key"]: low}))
            second = self.header(dict(settings, **{entry["key"]: high}))
            return job, first, second

        with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
            for job, first, second in pool.map(run, jobs):
                entry, low, high = job
                key, macro = entry["key"], entry["cfg"]
                for value, macros in ((low, first), (high, second)):
                    want = self.expected_macro(entry, value)
                    if macros.get(macro) != want:
                        self.error("Makefile: %s=%s writes %s = %s, expected "
                                   "%s" % (key, value, macro,
                                           macros.get(macro), want))
                changed = {name for name in set(first) | set(second)
                           if first.get(name) != second.get(name)}
                extra = changed - {macro} - set(entry["also"])
                if extra:
                    self.error("Makefile: %s also changes %s"
                               % (key, ", ".join(sorted(extra))))

    # --------------------------------------------------------------- 3: RTL

    @staticmethod
    def code(text):
        """Verilog without its comments."""
        text = re.sub(r"/\*.*?\*/", " ", text, flags=re.S)
        return re.sub(r"//[^\n]*", "", text)

    def check_rtl(self):
        common = self.files("boards/**/*.v")
        common += [name for name in self.files("include/*.vh")
                   if name != HEADER]
        common += self.files("mk/*.tcl")
        common_text = "\n".join(self.code(self.read(n)) for n in common)
        for tree in options.RTL_TREES:
            base = "rtl/gpu/" + tree
            top_name = base + "/top/atg_top.v"
            top = self.code(self.read(top_name))
            names = self.files(base + "/**/*.v") + self.files(base
                                                             + "/**/*.vh")
            text = "\n".join(self.code(self.read(n)) for n in names)
            words = set(re.findall(r"\w+", text + "\n" + common_text))
            params = set(re.findall(
                r"\bparameter\s+(?:integer\s+)?(?:\[[^\]]*\]\s*)?(\w+)\s*=",
                top))
            for entry in options.OPTIONS:
                key = entry["key"]
                if entry["param"] and entry["param"] not in params:
                    self.error("%s: no parameter %s (%s)"
                               % (top_name, entry["param"], key))
                macro = entry["cfg"]
                if not macro or macro in words:
                    continue
                if entry["kind"] in ("noeffect", "build"):
                    continue
                self.differ("%s: nothing reads %s (%s)" % (base, macro, key),
                            "reader", key=key)

    def check_known_rtl(self):
        trees = ["rtl/gpu/" + tree for tree in options.RTL_TREES]

        def tops():
            return [self.read(t + "/top/atg_top.v") for t in trees]

        def aniso(tree):
            text = self.read(tree + "/tu/atg_tu.v")
            block = text[text.find("g_aniso"):]
            return ".req_valid(1'b0)" in block

        detectors = {
            "xcku5p-fixed": lambda: all(
                port in self.read(XCKU5P_TOP) for port in
                (".RX_ENABLE_CPOLY(0)", ".TU_NEAREST_ONLY(1)",
                 ".TU_ONE_TAP(1)")),
            "aniso-tied": lambda: all(aniso(t) for t in trees),
            "hiz-tied": lambda: all(
                "assign hiz_cull = 1'b0;" in
                self.read(t + "/rx/atg_rx_scan.v") for t in trees),
            "vf-lines": lambda: not any(
                re.search(r"parameter[^=;\n]*\bVF_CACHE_LINES\b",
                          self.read(n))
                for t in trees for n in self.files(t + "/vf/*.v")),
        }
        for entry in options.known_entries("rtl"):
            if detectors[entry["name"]]():
                self.known("rtl", name=entry["name"])

    # -------------------------------------------------------- 4: capability

    ALIASES = {
        "MESH": "MESH_SHADER",
        "FFILT": "TEX_FFILT",
        "DUAL_SRC": "DUAL_SOURCE",
        "HW_WALKER": "MMU",
        "LOGICOP": "LOGIC_OP",
        "LDS_KB": "LDS_SIZE_KB",
        "DYNAMIC_BLEND": "MRT_BLEND",
        "MAX_COLOR_ATTACHMENTS": "MAX_MRT",
        "ZERO_INIT_WORKGROUP_MEM": "ZERO_INIT_WG_MEM",
    }

    def cap_name(self, word, bit, name):
        name = name.upper()
        if name.startswith("CAP_"):
            name = name[4:]
        if word == 2 and bit == 27 and name == "RESERVED":
            name = "TASK_SHADER"
        if word == 3 and bit == 14 and name == "COLOR_LUT":
            name = "RESERVED"
        return self.ALIASES.get(name, name)

    def spec_bits(self):
        """({(word, bit): name}, {(word, low, high): name}) of the spec."""
        text = self.read(GHCI_SPEC)
        parts = {}
        parts[2] = text.split("#### 3.2.1 ", 1)[1].split("\n#### ", 1)[0]
        features = text.split("#### 3.2.2 ", 1)[1].split("\n#### ", 1)[0]
        parts[3], rest = features.split("**EXT_CAP_FEATURE2", 1)
        parts[18], parts[4] = rest.split("**EXT_CAP_FMT0", 1)
        rows = []
        for match in re.finditer(
                r"^\| \[(\d+)(?::(\d+))?\] \| (\w+) \|", parts[2], re.M):
            rows.append((2,) + match.groups())
        for word in (3, 18):
            for match in re.finditer(
                    r"^- `\[(\d+)(?::(\d+))?\] (\w+)`", parts[word], re.M):
                rows.append((word,) + match.groups())
        for match in re.finditer(
                r"^- `\[(\d+)(?::(\d+))?\]`: `(\w+)", parts[4], re.M):
            rows.append((4,) + match.groups())
        bits, fields = {}, {}
        for word, high, low, name in rows:
            high = int(high)
            if low is None:
                bits[(word, high)] = self.cap_name(word, high, name)
            else:
                fields[(word, int(low), high)] = self.cap_name(
                    word, int(low), name)
        return bits, fields

    def rtl_bits(self, tree):
        name = "rtl/gpu/%s/cp/atg_cp_caps.v" % tree
        text = self.read(name)
        bits = {}
        for word, function in ((2, "calc_device_caps"),
                               (3, "calc_ext_cap_feature"),
                               (4, "calc_ext_cap_fmt0"),
                               (18, "calc_ext_cap_feature2")):
            start = re.search(r"\b%s =" % function, text)
            if not start:
                self.error("%s: no %s" % (name, function))
                continue
            block = text[start.start():].split("};", 1)[0]
            for high, low, label in re.findall(
                    r"/\*\s*\[(\d+)(?::(\d+))?\]\s*([A-Za-z0-9_]+)", block):
                if not low:
                    bits[(word, int(high))] = self.cap_name(word, int(high),
                                                            label)
        return name, bits

    def header_bits(self, name, patterns):
        bits = {}
        text = self.read(name)
        for word, prefix in patterns:
            for label, bit in re.findall(
                    r"^#define %s(\w+)\s+\(1u << (\d+)\)" % prefix, text,
                    re.M):
                bits[(word, int(bit))] = self.cap_name(word, int(bit), label)
        return bits

    def check_caps(self):
        bits, fields = self.spec_bits()
        sources = [self.rtl_bits(tree) for tree in options.RTL_TREES]
        sources.append((DRIVER_HEADER, self.header_bits(DRIVER_HEADER, (
            (2, "GHCI_DEV_CAP_"), (3, "GHCI_EXT_FEAT_"),
            (4, "GHCI_EXT_FMT_"), (18, "GHCI_CAP2_")))))
        sources.append((FIRMWARE_HEADER, self.header_bits(FIRMWARE_HEADER, (
            (3, "GHCI_CAP_FEAT_"), (4, "GHCI_CAP_FMT0_"),
            (18, "GHCI_CAP2_")))))
        words = dict(re.findall(r"^#define GHCI_CAP_W_(\w+)\s+(\d+)u",
                                self.read(FIRMWARE_HEADER), re.M))
        for label, word in options.CAP_WORDS.items():
            if words.get(label) != str(word):
                self.error("%s: GHCI_CAP_W_%s is %s, expected %d"
                           % (FIRMWARE_HEADER, label, words.get(label), word))
        for source, found in sources:
            for (word, bit), name in sorted(found.items()):
                field = next((f for f in fields if f[0] == word
                              and f[1] <= bit <= f[2]), None)
                if (word, bit) in bits:
                    wrong = bits[(word, bit)] != name
                    there = bits[(word, bit)]
                elif field:
                    there = fields[field]
                    wrong = not name.startswith(there)
                else:
                    wrong, there = name != "RESERVED", "nothing"
                if wrong:
                    self.differ("%s: word %d bit %d is %s, %s has %s"
                                % (source, word, bit, name, GHCI_SPEC, there),
                                "cap", source=source, word=word, bit=bit)
        # Word 18 is one bit per feature: every source names every bit.
        for source, found in sources:
            for (word, bit), name in sorted(bits.items()):
                if word == 18 and (word, bit) not in found:
                    self.differ("%s: word 18 bit %d (%s) is missing"
                                % (source, bit, name), "cap-missing",
                                word=word, bit=bit)
        # The bits the table gives.
        for entry in options.OPTIONS:
            if not entry["cap"]:
                continue
            label, bit, name = entry["cap"]
            word = options.CAP_WORDS[label]
            name = self.cap_name(word, bit, name)
            # A bit may be one of a field that the specification names once.
            field = next((f for f in fields if f[0] == word
                          and f[1] <= bit <= f[2]), None)
            in_field = field and name.startswith(fields[field])
            if bits.get((word, bit)) != name and not in_field:
                self.error("mk/options.py: %s gives word %d bit %d %s, %s has "
                           "%s" % (entry["key"], word, bit, name, GHCI_SPEC,
                                   bits.get((word, bit))))
            for source, found in sources[:len(options.RTL_TREES) + 1]:
                if found.get((word, bit)) != name:
                    self.error("%s: word %d bit %d is not %s (%s)"
                               % (source, word, bit, name, entry["key"]))

    # ----------------------------------------------------- 5: spec/atg3.md

    def spec_names(self, cell):
        """The option names of a row's first cell, abbreviations resolved."""
        tokens = []
        for token in re.findall(r"`([^`]+)`", cell):
            parts = token.split("/")
            tokens += [parts[0]] + parts[1:]
        all_names = [e["key"] for e in options.OPTIONS]
        all_names += list(options.REMOVED) + list(options.SPEC_ALIASES)
        names = []
        for token in tokens:
            if token.startswith("CONFIG_"):
                names.append(token)
                continue
            if not names:
                continue
            first = names[0]
            candidates = [n for n in all_names if n.endswith("_" + token)]
            if not candidates:
                names.append(token)
                continue
            names.append(max(candidates, key=lambda n: len(
                os.path.commonprefix([n, first]))))
        return names

    @staticmethod
    def stripped(cell):
        return re.sub(r"\([^()]*\)", "", cell)

    def spec_defaults(self, cell, count):
        head = self.stripped(cell)
        head = re.split(r",(?=\s*`)", head)[0]
        tokens = re.findall(r"`([^`]+)`", head)
        if len(tokens) == 1:
            tokens = tokens[0].split("/")
        if len(tokens) == count:
            return tokens
        return [tokens[0]] * count if tokens else [None] * count

    @staticmethod
    def spec_values(entry, cell):
        """Whether the values of a cell are those of the option."""
        if entry["type"] == "int":
            have = list(entry["range"])
        else:
            have = entry["choices"]
        if not all(str(v).isdigit() for v in have):
            return all(str(v) in cell for v in have)
        have = [int(v) for v in have]
        span = re.search(r"(\d+)\.\.(\d+)", cell)
        if span:
            return (min(have), max(have)) == (int(span.group(1)),
                                              int(span.group(2)))
        return set(have) == {int(v) for v in re.findall(r"\d+", cell)}

    def check_spec(self):
        lines = self.read(ATG3_SPEC).split("\n")
        start = next(i for i, line in enumerate(lines)
                     if line.startswith("## §2"))
        presets = [options.effective(options.load(self.root,
                                                  self.path(name))[0])
                   for name in BASE_PRESETS]
        for number in range(start + 1, len(lines)):
            line = lines[number]
            if line.startswith("## "):
                break
            if (not line.startswith("| `CONFIG_")
                    or line.startswith("| `CONFIG_*`")):
                continue
            cells = [c.strip() for c in re.split(r"(?<!\\)\|", line)[1:-1]]
            where = "%s:%d" % (ATG3_SPEC, number + 1)
            names = self.spec_names(re.sub(r"\(§[^)]*\)", "", cells[0]))
            catalog = len(cells) == 6
            if not catalog and len(cells) != 5:
                self.error("%s: a row of %d cells" % (where, len(cells)))
                continue
            macros = re.findall(r"`([^`]+)`", cells[1])
            params = re.findall(r"`([^`]+)`", cells[2]) if catalog else []
            groups = cells[3].split(" / ") if catalog else []
            defaults = (self.spec_defaults(cells[4], len(names)) if catalog
                        else [])
            for index, name in enumerate(names):
                key = options.SPEC_ALIASES.get(name, name)
                entry = options.BY_KEY.get(key)
                if entry is None:
                    self.differ("%s: %s is not an option" % (where, name),
                                "spec", key=name)
                    continue
                if entry["type"] == "derived":
                    continue
                macro = entry["cfg"]
                if macro and not any(
                        fnmatch.fnmatch(macro, m)
                        or macro.endswith("_" + m) for m in macros):
                    self.differ("%s: %s is written as %s" % (where, name,
                                                             macro),
                                "spec-macro", key=name)
                if not catalog:
                    for column, values in zip((3, 4), presets):
                        found = re.findall(r"`([^`]+)`",
                                           self.stripped(cells[column]))
                        if not found or found[0] != values[key]:
                            self.differ(
                                "%s: %s of %s is %s, the file has %s"
                                % (where, name, BASE_PRESETS[column - 3],
                                   found[:1], values[key]),
                                "spec-preset", key=name)
                    continue
                param = entry["param"]
                if param and not any(fnmatch.fnmatch(param, p)
                                     for p in params):
                    self.differ("%s: %s has the parameter %s" % (where, name,
                                                                 param),
                                "spec-param", key=name)
                group = (groups[index] if len(groups) == len(names)
                         else cells[3])
                if not self.spec_values(entry, group):
                    self.differ("%s: %s has the values %s, the spec gives %s"
                                % (where, name, ", ".join(map(str, (
                                    entry["range"] or entry["choices"]))),
                                   group), "spec-values", key=name)
                if defaults[index] != entry["default"]:
                    self.differ("%s: %s defaults to %s, the spec gives %s"
                                % (where, name, entry["default"],
                                   defaults[index]), "spec-default", key=name)

    # ---------------------------------------------------- 6: configurations

    def check_configs(self):
        makefile = self.read("Makefile")
        defaulted = set(re.findall(r"^(CONFIG_\w+)\s*\?=", makefile, re.M))
        names = self.files(options.PRESET_DIR + "/**/*.mk")
        names.append(options.TEMPLATE_FILE)
        for name in names:
            try:
                explicit, _, unknown, removed = options.load(self.root,
                                                             self.path(name))
            except options.ConfigError as error:
                self.error("%s: %s" % (name, error))
                continue
            for key in unknown + removed:
                self.error("%s: %s is not an option" % (name, key))
            values = options.effective(explicit)
            used = []
            for message in options.config_errors(values, used):
                self.error("%s: %s" % (name, message))
            for entry in used:
                self.used.add(options.KNOWN.index(entry))
            for entry in options.OPTIONS:
                key = entry["key"]
                if (entry["type"] == "derived" or entry["spec_only"]
                        or key in explicit or key in defaulted):
                    continue
                if options.default_of(entry, values) != "0":
                    self.error("%s: %s is not set and the Makefile has no "
                               "default for it" % (name, key))

    # ---------------------------------------------------------- 7: template

    def check_template(self):
        if self.read(options.TEMPLATE_FILE) != options.template_text():
            self.error("%s differs from mk/options.py; run "
                       "python3 mk/options.py --write-template"
                       % options.TEMPLATE_FILE)

    def run(self):
        for check in (self.check_names, self.check_defaults,
                      self.check_header, self.check_rtl,
                      self.check_known_rtl, self.check_caps, self.check_spec,
                      self.check_configs, self.check_template):
            try:
                check()
            except (OSError, RuntimeError, IndexError, ValueError,
                    KeyError, options.ConfigError,
                    subprocess.TimeoutExpired) as error:
                self.error("%s: %r" % (check.__name__, error))
        for index, entry in enumerate(options.KNOWN):
            if index not in self.used:
                what = {k: v for k, v in entry.items()
                        if k not in ("check", "note")}
                self.error("mk/options.py: KNOWN entry no longer found, "
                           "remove it: %s %s (%s)" % (entry["check"], what,
                                                      entry["note"]))
        return self.errors


def main(argv):
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    if argv[:1] == ["--root"] and len(argv) == 2:
        root = os.path.abspath(argv[1])
    elif argv:
        print("usage: check-options.py [--root DIR]", file=sys.stderr)
        return 2
    errors = Checker(root).run()
    for message in errors:
        print("check-options: %s" % message, file=sys.stderr)
    if errors:
        print("check-options: %d differences" % len(errors), file=sys.stderr)
        return 1
    print("check-options: the sources agree (%d known differences)"
          % len(options.KNOWN))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
