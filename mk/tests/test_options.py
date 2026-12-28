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
        for name in ("CONFIG_TU_ENABLE_BC6H", "CONFIG_TU_ENABLE_BC7"):
            self.refused({}, {name: "1"}, "needs CONFIG_TU_ENABLE_BC = 1")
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


def make_header(text):
    """(exit status, header lines, make's messages) of a configuration."""
    root = work_root("make")
    path = os.path.join(root, "one.mk")
    with open(path, "w", encoding="utf-8") as stream:
        stream.write(text)
    environment = {name: value for name, value in os.environ.items()
                   if not name.startswith("CONFIG_")
                   and name not in ("MAKEFLAGS", "MFLAGS", "MAKELEVEL", "CFG")}
    result = subprocess.run(
        ["make", "-s", "-n", "-B", "include/atg_config.vh", "CFG=%s" % path],
        cwd=ROOT, env=environment, capture_output=True, text=True, timeout=60)
    return result.returncode, result.stdout, result.stderr


XCKU5P = {"CONFIG_TARGET_PLATFORM": "fpga", "TARGET_PRESET": "xcku5p"}
ASIC = {"CONFIG_TARGET_PLATFORM": "asic", "CONFIG_USE_NOC_FABRIC": "1"}


class Display(unittest.TestCase):
    CURSOR_ON = "`define CFG_DC_ENABLE_CURSOR 1"
    CURSOR_OFF = "`define CFG_DC_ENABLE_CURSOR 0"

    def test_preset_display(self):
        for name, mode, cursor in (
                ("atg3-gfx-vk10-fpga-xcku5p", "FIXED_640x480", "NONE"),
                ("atg3-gfx-vk13-fpga-xcku5p", "FIXED_640x480", "NONE"),
                ("atg3-gfx-su1-asic", "FREE_1920x1080", "ALPHA")):
            with self.subTest(preset=name):
                values = menuconfig.load_preset(ROOT, name).values
                self.assertEqual(values["CONFIG_DC_MODE"], mode)
                self.assertEqual(values["CONFIG_DC_CURSOR"], cursor)
                self.assertEqual(values["CONFIG_DC_NUM"], "1")

    def test_cursor_macro(self):
        for value, line in (("ALPHA", self.CURSOR_ON),
                            ("NONE", self.CURSOR_OFF)):
            status, out, _ = make_header("CONFIG_DC_CURSOR = %s\n" % value)
            self.assertEqual(status, 0)
            self.assertIn(line.replace("`", "\\`"), out)

    def test_mode_follows_the_board(self):
        self.assertEqual(options.effective(XCKU5P)["CONFIG_DC_MODE"],
                         "FIXED_640x480")
        for explicit in (ASIC, {"TARGET_PRESET": "zcu106"}):
            self.assertEqual(options.effective(explicit)["CONFIG_DC_MODE"],
                             "FREE_1920x1080")

    def test_board_fixes_the_mode_and_refuses_the_alpha_cursor(self):
        config = menuconfig.Config(XCKU5P)
        self.assertIn("fixed at FIXED_640x480",
                      config.set({"CONFIG_DC_MODE": "FREE_1920x1080"})[0])
        self.assertIn("CONFIG_DC_MODE = FREE_1920x1080",
                      config.set({"CONFIG_DC_CURSOR": "ALPHA"})[0])
        self.assertEqual(menuconfig.Config(ASIC).set(
            {"CONFIG_DC_CURSOR": "ALPHA"}), [])

    def test_changing_the_board_moves_the_mode(self):
        config = menuconfig.Config({"TARGET_PRESET": "zcu106",
                                    "CONFIG_DC_MODE": "FREE_1920x1080",
                                    "CONFIG_DC_CURSOR": "ALPHA"})
        # The ALPHA cursor cannot stay on the board with the fixed mode.
        self.assertEqual(
            options.cascade(config.explicit, "TARGET_PRESET", "xcku5p"),
            {"TARGET_PRESET": "xcku5p", "CONFIG_DC_CURSOR": "NONE"})
        self.assertEqual(config.set({"TARGET_PRESET": "xcku5p",
                                     "CONFIG_DC_CURSOR": "NONE"}), [])
        self.assertEqual(config.values["CONFIG_DC_MODE"], "FIXED_640x480")

    def test_unimplemented_values(self):
        for key, value in (("CONFIG_DC_CURSOR", "1BIT"),
                           ("CONFIG_DC_NUM", "2"),
                           ("CONFIG_DC_MODE", "FIXED_1280x720"),
                           ("CONFIG_DC_LANES", "1"),
                           ("CONFIG_DC_LANE_BLEND", "ALPHA"),
                           ("CONFIG_DC_LANE_STRETCH", "1")):
            with self.subTest(option=key):
                errors = menuconfig.Config(ASIC).set({key: value})
                self.assertIn("there is no implementation yet", errors[0])

    def test_old_cursor_name_is_refused(self):
        root = work_root("old", "CONFIG_DC_ENABLE_CURSOR = 0\n")
        for arguments in (["--check"], ["--show"], []):
            status, _, err = run("--root", root, *arguments)
            self.assertEqual(status, 1, arguments)
            self.assertIn("changed to CONFIG_DC_CURSOR", err)
        status, _, err = run("--root", work_root("old2"), "--set",
                             "CONFIG_DC_ENABLE_CURSOR=1")
        self.assertEqual(status, 1)
        self.assertIn("changed to CONFIG_DC_CURSOR", err)

    def test_old_cursor_name_in_make(self):
        old, new = "CONFIG_DC_ENABLE_CURSOR = %s\n", "CONFIG_DC_CURSOR = %s\n"
        for text, line in (
                (old % "1", self.CURSOR_ON),
                (old % "0", self.CURSOR_OFF),
                (old % "1" + new % "ALPHA", self.CURSOR_ON),
                (old % "0" + new % "NONE", self.CURSOR_OFF)):
            with self.subTest(text=text):
                status, out, err = make_header(text)
                self.assertEqual(status, 0, err)
                self.assertIn("changed to CONFIG_DC_CURSOR; write", err)
                self.assertIn(line.replace("`", "\\`"), out)
        for text in (old % "1" + new % "NONE", old % "1" + new % "1BIT",
                     old % "0" + new % "1BIT", old % "0" + new % "ALPHA",
                     old % "yes"):
            with self.subTest(text=text):
                status, _, err = make_header(text)
                self.assertNotEqual(status, 0)
                self.assertIn("changed to CONFIG_DC_CURSOR", err)


class Cascade(unittest.TestCase):
    def test_incomplete_decoders_are_off_unless_chosen(self):
        explicit = {"CONFIG_TU_ENABLE_FFILT": "1", "CONFIG_TU_ENABLE_BC": "1"}
        values = options.effective(explicit)
        for name in ("CONFIG_TU_ENABLE_BC6H", "CONFIG_TU_ENABLE_BC7",
                     "CONFIG_ENABLE_ASTC", "CONFIG_ENABLE_ASTC_HDR"):
            self.assertEqual(values[name], "0", name)
        explicit["CONFIG_TU_ENABLE_BC7"] = "1"
        self.assertEqual(
            options.cascade(explicit, "CONFIG_TU_ENABLE_FFILT", "0"),
            {"CONFIG_TU_ENABLE_FFILT": "0", "CONFIG_TU_ENABLE_BC": "0",
             "CONFIG_TU_ENABLE_BC7": "0"})

    def test_turning_off_takes_the_dependents(self):
        explicit = {"CONFIG_TU_ENABLE_FFILT": "1", "CONFIG_TU_ENABLE_BC": "1",
                    "CONFIG_TU_ENABLE_ETC2": "1"}
        self.assertEqual(
            options.cascade(explicit, "CONFIG_TU_ENABLE_FFILT", "0"),
            {"CONFIG_TU_ENABLE_FFILT": "0", "CONFIG_TU_ENABLE_BC": "0",
             "CONFIG_TU_ENABLE_ETC2": "0"})

    def test_a_chain_is_followed(self):
        explicit = dict(ASIC, CONFIG_DC_LANES="0", CONFIG_DC_CURSOR="ALPHA")
        self.assertEqual(
            options.cascade(explicit, "CONFIG_HAS_DISP", "0"),
            {"CONFIG_HAS_DISP": "0", "CONFIG_DC_CURSOR": "NONE"})

    def test_minor_version_dependents(self):
        explicit = {key: "1" for key in options.MINOR_KEYS}
        explicit["CONFIG_ENABLE_SYNC2"] = "1"
        self.assertEqual(
            options.cascade(explicit, "CONFIG_ENABLE_EDS", "0"),
            {"CONFIG_ENABLE_EDS": "0", "CONFIG_ENABLE_SYNC2": "0"})


class MenuState(unittest.TestCase):
    def menu(self, explicit=None, name="menu"):
        return menuconfig.Menu(menuconfig.Config(explicit), work_root(name))

    def at(self, menu, key):
        menu.search(key)
        self.assertEqual(menu.entry()["key"], key)
        return menu

    def row(self, menu):
        return menu.rows()[menu.cursor]

    def test_sections_then_options(self):
        menu = self.menu()
        self.assertEqual(menu.entry(), None)
        self.assertEqual(len(menu.rows()), len(options.SECTIONS))
        menu.move(1)
        menu.change()
        self.assertEqual(menu.section, "su")
        menu.back()
        self.assertEqual((menu.section, menu.cursor), (None, 1))

    def test_every_offered_option_is_shown(self):
        menu = self.menu()
        shown = []
        for index in range(len(menu.sections())):
            menu.cursor = index
            menu.open()
            shown += [entry["key"] for entry in menu.entries()]
            self.assertEqual(len(menu.rows()), len(menu.entries()))
            menu.back()
        self.assertEqual(sorted(shown), sorted(
            e["key"] for e in options.OPTIONS if options.is_offered(e)))

    def test_marks(self):
        menu = self.menu()
        self.at(menu, "CONFIG_HAS_VF")
        self.assertEqual(self.row(menu), ("  %-17s Vertex fetcher (VF)"
                                          % "[*]", False))
        self.at(menu, "CONFIG_TU_ENABLE_BC")
        self.assertEqual(self.row(menu), ("  %-17s BC1-BC5 textures"
                                          % "- -", True))
        self.at(menu, "CONFIG_ROP_STENCIL")
        self.assertTrue(self.row(menu)[0].startswith("  -*-"))
        self.at(menu, "CONFIG_DC_MODE")
        self.assertTrue(self.row(menu)[0].startswith("  -FIXED_640x480-"))
        self.at(menu, "CONFIG_SU_NPHYS")
        self.assertTrue(self.row(menu)[0].startswith("  <8>"))

    def test_the_reason_is_shown_and_nothing_changes(self):
        menu = self.at(self.menu(), "CONFIG_TU_ENABLE_BC")
        menu.change()
        self.assertIn("Floating-point filter = 1 (now 0)", menu.status)
        self.assertIn("BC1-BC5 textures = 1 needs Floating-point filter = 1 "
                      "(now 0)", menu.info())
        self.assertFalse(menu.modified)
        self.assertEqual(menu.config.values["CONFIG_TU_ENABLE_BC"], "0")

    def test_disabling_asks_first(self):
        explicit = {"CONFIG_TU_ENABLE_FFILT": "1", "CONFIG_TU_ENABLE_BC": "1"}
        menu = self.at(self.menu(explicit), "CONFIG_TU_ENABLE_FFILT")
        menu.change()
        self.assertIn("  BC1-BC5 textures = 0", menu.pending_lines())
        menu.answer(False)
        self.assertEqual(menu.config.values["CONFIG_TU_ENABLE_FFILT"], "1")
        self.assertFalse(menu.modified)
        menu.change()
        menu.answer(True)
        self.assertEqual(menu.config.values["CONFIG_TU_ENABLE_FFILT"], "0")
        self.assertEqual(menu.config.values["CONFIG_TU_ENABLE_BC"], "0")
        self.assertTrue(menu.modified)

    def test_search_wraps_and_repeats(self):
        menu = self.menu()
        menu.search("lane")
        first = menu.entry()["key"]
        seen = [first]
        while True:
            menu.search("")
            if menu.entry()["key"] == first:
                break
            seen.append(menu.entry()["key"])
        self.assertIn("CONFIG_SU_NPHYS", seen)
        self.assertIn("CONFIG_DC_LANES", seen)
        menu.search("no such thing")
        self.assertIn("No option matches", menu.status)

    def test_save(self):
        menu = self.at(self.menu(name="menu-save"), "CONFIG_HAS_VF")
        menu.change()
        self.assertTrue(menu.modified)
        menu.save()
        self.assertFalse(menu.modified)
        config = menuconfig.Config.load(menu.root)
        self.assertEqual(config.values["CONFIG_HAS_VF"], "0")

    def test_frame(self):
        menu = self.at(self.menu(), "CONFIG_DC_CURSOR")
        for height, width in ((24, 80), (10, 40), (60, 200)):
            frame = menu.frame(height, width)
            self.assertEqual(len(frame), height)
            self.assertTrue(all(len(text) <= width for text, _ in frame))
            self.assertTrue(any(style.startswith("cursor")
                                for _, style in frame))
        self.assertIn("no implementation yet: 1BIT",
                      "\n".join(menu.help_lines()))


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
