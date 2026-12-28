#!/usr/bin/env python3
# ==============================================================================
# Tests of the build option table and mk/menuconfig.py
# Copyright (C) 2026 Awe Morris
# SPDX-License-Identifier: Zlib
# ==============================================================================
"""python3 mk/tests/test_options.py, from anywhere.

The tests write under build/test-options only and need make.
"""

import contextlib
import glob
import io
import os
import re
import shutil
import subprocess
import sys
import unittest

sys.dont_write_bytecode = True
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "mk"))

import menuconfig  # noqa: E402
import options  # noqa: E402

WORK = os.path.join(ROOT, "build", "test-options")
PRESETS = sorted(glob.glob(os.path.join(ROOT, "config", "*.mk")))


def work_root(name, config_mk="# the defaults\n"):
    """A top directory with the presets and this config.mk."""
    root = os.path.join(WORK, name)
    shutil.copytree(os.path.join(ROOT, "config"),
                    os.path.join(root, "config"), dirs_exist_ok=True)
    with open(os.path.join(root, "config.mk"), "w",
              encoding="utf-8") as stream:
        stream.write(config_mk)
    return root


def read(path):
    with open(path, "r", encoding="utf-8") as stream:
        return stream.read()


def run(*arguments):
    """(exit status, standard output, standard error) of menuconfig.py."""
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        try:
            status = menuconfig.main(list(arguments))
        except SystemExit as exit_:
            status = exit_.code
    return status, out.getvalue(), err.getvalue()


def header(configuration):
    """The lines the Makefile writes into the header for a configuration."""
    environment = {name: value for name, value in os.environ.items()
                   if not name.startswith("CONFIG_")
                   and name not in ("MAKEFLAGS", "MFLAGS", "MAKELEVEL", "CFG")}
    result = subprocess.run(
        ["make", "-s", "-n", "-B", "include/atg_config.vh",
         "CFG=%s" % configuration], cwd=ROOT, env=environment,
        capture_output=True, text=True, timeout=60, check=True)
    return [line for line in result.stdout.split("\n")
            if line.startswith("echo ") and "DO NOT EDIT" not in line]


class Presets(unittest.TestCase):
    def test_load_and_write_keep_the_header(self):
        root = work_root("header")
        for path in PRESETS:
            name = os.path.basename(path)[:-3]
            with self.subTest(preset=name):
                config = menuconfig.load_preset(ROOT, name)
                written = config.write(root, "copy-" + name)
                expected = header(path)
                self.assertGreater(len(expected), 50)
                self.assertEqual(header(written), expected)
                again = menuconfig.Config.load(root, written)
                self.assertEqual(again.values, config.values)

    def test_presets_are_accepted(self):
        for path in PRESETS:
            with self.subTest(preset=os.path.basename(path)):
                status, _, err = run("--root", ROOT, "--check", path)
                self.assertEqual(status, 0, err)

    def test_template_is_current(self):
        self.assertEqual(read(os.path.join(ROOT, "config.mk.template")),
                         options.template_text())

    def test_preset_starts_from_the_defaults(self):
        root = work_root("preset", "CONFIG_SU_NWARPS = 2\n"
                         "CONFIG_ENABLE_SYNC2 = 1\nTOP = my_top\n")
        status, _, err = run("--root", root, "--preset",
                             "atg3-gfx-vk10-fpga-xcku5p")
        self.assertEqual(status, 0, err)
        config = menuconfig.Config.load(root)
        expected = menuconfig.load_preset(ROOT, "atg3-gfx-vk10-fpga-xcku5p")
        self.assertEqual(config.values, expected.values)


class Changes(unittest.TestCase):
    def refused(self, explicit, changes, reason):
        config = menuconfig.Config(explicit)
        errors = config.set(changes)
        self.assertTrue(any(reason in error for error in errors),
                        "%s not in %s" % (reason, errors))
        self.assertEqual(config.explicit, explicit)

    def test_missing_dependency(self):
        self.refused({}, {"CONFIG_NSU": "4"},
                     "needs CONFIG_TARGET_PLATFORM = asic (now fpga)")
        self.refused({}, {"CONFIG_TU_ENABLE_BC": "1"},
                     "needs CONFIG_TU_ENABLE_FFILT = 1")
        self.refused({"CONFIG_USE_NOC_FABRIC": "0"},
                     {"CONFIG_TARGET_PLATFORM": "asic"},
                     "needs CONFIG_USE_NOC_FABRIC = 1")
        self.refused({}, {"CONFIG_ENABLE_SYNC2": "1"},
                     "CONFIG_ENABLE_EDS")

    def test_disabling_names_the_dependents(self):
        explicit = {"CONFIG_TU_ENABLE_FFILT": "1", "CONFIG_TU_ENABLE_BC": "1"}
        self.refused(explicit, {"CONFIG_TU_ENABLE_FFILT": "0"},
                     "CONFIG_TU_ENABLE_BC = 1 needs")
        config = menuconfig.Config(explicit)
        self.assertEqual(config.set({"CONFIG_TU_ENABLE_FFILT": "0",
                                     "CONFIG_TU_ENABLE_BC": "0"}), [])

    def test_errors_are_mended_one_by_one(self):
        config = menuconfig.Config({"CONFIG_TU_ENABLE_BC": "1",
                                    "CONFIG_TU_ENABLE_ETC2": "1"})
        self.assertEqual(config.set({"CONFIG_TU_ENABLE_BC": "0"}), [])
        with self.assertRaises(options.ConfigError):
            config.write(work_root("mend"))
        self.assertEqual(config.set({"CONFIG_TU_ENABLE_ETC2": "0"}), [])

    def test_changes_are_checked_together(self):
        config = menuconfig.Config()
        self.assertEqual(config.set({"CONFIG_TARGET_PLATFORM": "asic",
                                     "CONFIG_USE_NOC_FABRIC": "1",
                                     "CONFIG_NSU": "8"}), [])
        self.assertEqual(config.values["CONFIG_ROP_STENCIL"], "0")

    def test_what_cannot_be_chosen(self):
        self.refused({}, {"CONFIG_RX_ENABLE_POLYGON_MODE": "1"},
                     "no RTL tree implements it")
        self.refused({}, {"CONFIG_ROP_STENCIL": "0"}, "fixed at 1")
        self.refused({}, {"CONFIG_RX_ENABLE_EARLY_Z": "0"},
                     "cannot be chosen")
        self.refused({}, {"GHCI_MINOR": "1"}, "computed")

    def test_unknown_names_and_values(self):
        self.refused({}, {"CONFIG_FOO": "1"}, "unknown option")
        self.refused({}, {"CONFIG_ENABLE_BDA": "1"}, "had no effect")
        self.refused({}, {"CONFIG_SU_NWARPS": "3"}, "the values are")
        self.refused({}, {"CONFIG_MAX_FB_LAYERS": "5000"}, "1 to 4096")

    def test_defaults_follow(self):
        values = options.effective({"CONFIG_VK13_PROFILE": "1"})
        self.assertEqual(values["CONFIG_MAX_VIEWPORTS"], "16")
        self.assertEqual(values["CONFIG_ENABLE_EDS"], "1")
        self.assertEqual(values["GHCI_MINOR"], "0")
        explicit = {key: "1" for key in options.MINOR_KEYS}
        self.assertEqual(options.effective(explicit)["GHCI_MINOR"], "1")

    def test_menu_cycles_over_the_accepted_values(self):
        config = menuconfig.Config({"CONFIG_NSU": "2"})
        self.assertEqual(menuconfig.next_value(config, "CONFIG_NSU"),
                         (True, "CONFIG_NSU = 0"))
        changed, message = menuconfig.next_value(config,
                                                 "CONFIG_TU_ENABLE_BC")
        self.assertFalse(changed)
        self.assertIn("CONFIG_TU_ENABLE_FFILT", message)


class CommandLine(unittest.TestCase):
    def test_refused_set_writes_nothing(self):
        root = work_root("set")
        status, _, err = run("--root", root, "--set", "CONFIG_NSU=4")
        self.assertEqual(status, 1)
        self.assertIn("CONFIG_TARGET_PLATFORM", err)
        self.assertEqual(read(os.path.join(root, "config.mk")),
                         "# the defaults\n")

    def test_set_writes_every_option(self):
        root = work_root("write", "TOP = my_top\n")
        status, _, err = run("--root", root, "--set", "CONFIG_NSU=2")
        self.assertEqual(status, 0, err)
        text = read(os.path.join(root, "config.mk"))
        names = re.findall(r"^(\w+)\s+= ", text, re.M)
        expected = [e["key"] for e in options.OPTIONS
                    if e["type"] != "derived" and not e["spec_only"]]
        self.assertEqual(names, expected + ["TOP"])
        self.assertEqual(menuconfig.Config.load(root).values["CONFIG_NSU"],
                         "2")

    def test_save_as(self):
        root = work_root("saveas")
        status, _, err = run("--root", root, "--set", "CONFIG_NSU=2",
                             "--save-as", "mine")
        self.assertEqual(status, 0, err)
        self.assertEqual(read(os.path.join(root, "config.mk")),
                         "# the defaults\n")
        saved = os.path.join(root, "config", "mine.mk")
        self.assertIn("CONFIG_NSU", read(saved))
        before = read(os.path.join(root, "config",
                                   "atg3-gfx-su1-asic.mk"))
        status, _, err = run("--root", root, "--save-as",
                             "atg3-gfx-su1-asic")
        self.assertEqual(status, 1)
        self.assertIn("include", err)
        self.assertEqual(read(os.path.join(root, "config",
                                           "atg3-gfx-su1-asic.mk")), before)

    def test_file_with_removed_and_unknown_names(self):
        root = work_root("names", "CONFIG_ENABLE_BDA = 1\n")
        status, out, err = run("--root", root, "--check")
        self.assertEqual(status, 0, err)
        self.assertIn("CONFIG_ENABLE_BDA", err)
        root = work_root("names", "CONFIG_FOO = 1\n")
        status, _, err = run("--root", root, "--check")
        self.assertEqual(status, 1)
        self.assertIn("CONFIG_FOO", err)

    def test_check_names_the_broken_dependency(self):
        root = work_root("check", "CONFIG_TU_ENABLE_BC = 1\n")
        status, _, err = run("--root", root, "--check")
        self.assertEqual(status, 1)
        self.assertIn("CONFIG_TU_ENABLE_FFILT", err)

    def test_reports(self):
        root = work_root("reports")
        status, out, _ = run("--root", root, "--show")
        self.assertEqual(status, 0)
        self.assertIn("Lumiere GPU Configuration", out)
        self.assertNotIn("CONFIG_TU_ENABLE_ANISO", out)
        status, out, _ = run("--root", root, "--list")
        self.assertIn("GHCI_MINOR", out)
        status, out, _ = run("--root", root, "--why", "CONFIG_TU_ENABLE_BC")
        self.assertEqual(status, 0)
        self.assertIn("needs CONFIG_TU_ENABLE_FFILT = 1", out)

    def test_usage_errors(self):
        self.assertEqual(run("--set", "novalue")[0], 2)
        self.assertEqual(run("--nothing")[0], 2)


if __name__ == "__main__":
    os.makedirs(WORK, exist_ok=True)
    unittest.main()
