#!/usr/bin/env python3
# ==============================================================================
# Lumiere GPU Configuration
# Copyright (C) 2026 Awe Morris
# SPDX-License-Identifier: Zlib
# ==============================================================================
"""Reads and changes the build configuration of the Lumiere GPU.

Without arguments on a terminal it shows a menu; the options below do the same
without one.  The options, their values and their dependencies are the table of
mk/options.py.  The configuration is config.mk; a configuration without it is
the defaults.

Exit status: 0, 1 for a configuration or a change that is refused, 2 for a
wrong command line.
"""

import argparse
import curses
import os
import re
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import options  # noqa: E402

TITLE = "Lumiere GPU Configuration"
PRESET_NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.-]*")


# ------------------------------------------------------------ configuration

class Config:
    """A configuration: the values it names and its other variables."""

    def __init__(self, explicit=None, extra=None, removed=()):
        self.explicit = dict(explicit or {})
        self.extra = dict(extra or {})
        self.removed = list(removed)

    @property
    def values(self):
        return options.effective(self.explicit)

    @classmethod
    def load(cls, root, path=None):
        explicit, extra, unknown, removed = options.load(root, path)
        if unknown:
            raise options.ConfigError("\n".join(
                "%s: unknown option" % name for name in unknown))
        return cls(explicit, extra, removed)

    def set(self, changes):
        """Apply the changes; return why they are refused, [] if they are
        not."""
        self.explicit, errors = options.change(self.explicit, changes)
        return errors

    def write(self, root, name=None):
        """Write config.mk, or config/NAME.mk; return the path."""
        if name is None:
            path = os.path.join(root, options.CONFIG_FILE)
            title = "Lumiere GPU build configuration"
        else:
            if not PRESET_NAME.fullmatch(name):
                raise options.ConfigError("%s: not a preset name" % name)
            path = preset_path(root, name)
            title = "Lumiere GPU configuration %s" % name
            if os.path.exists(path):
                with open(path, "r", encoding="utf-8") as stream:
                    if re.search(r"^\s*include\b", stream.read(), re.M):
                        raise options.ConfigError(
                            "%s uses include; it is not rewritten" % path)
        options.write_config(path, self.explicit, self.extra, title)
        return path


def preset_path(root, name):
    return os.path.join(root, options.PRESET_DIR, name + ".mk")


def load_preset(root, name):
    """The defaults and then the preset."""
    path = preset_path(root, name)
    if not os.path.exists(path):
        raise options.ConfigError("unknown preset %s" % name)
    return Config.load(root, path)


# ------------------------------------------------------------------ reports

def needs_text(entry):
    text = []
    for dep, want, when in entry["needs"]:
        part = "%s=%s" % (dep, want)
        if when:
            part += " for %s" % ",".join(when)
        text.append(part)
    return " ".join(text)


def shown_entries():
    return [entry for entry in options.OPTIONS
            if options.is_offered(entry)]


def show_text(config):
    values = config.values
    titles = dict(options.SECTIONS)
    lines = [TITLE]
    section = None
    for entry in shown_entries():
        if entry["section"] != section:
            section = entry["section"]
            lines += ["", "[%s]" % titles[section]]
        lines.append("  %-36s = %-6s # %s" % (entry["key"],
                                              values[entry["key"]],
                                              entry["label"]))
    return "\n".join(lines)


def list_text(config):
    values = config.values
    lines = ["%-36s %-8s %-6s %-8s %s" % ("name", "type", "value",
                                          "default", "needs")]
    for entry in shown_entries():
        key = entry["key"]
        default = ("-" if entry["type"] == "derived"
                   else options.default_of(entry, values))
        lines.append(("%-36s %-8s %-6s %-8s %s" % (
            key, entry["type"], values[key], default,
            needs_text(entry))).rstrip())
    return "\n".join(lines)


def why_text(config, key):
    """What an option is, what it needs and what needs it."""
    entry = options.BY_KEY.get(key)
    if entry is None or not options.is_offered(entry):
        raise options.ConfigError("%s: not an option that can be chosen" % key)
    values = config.values
    lines = ["%s: %s" % (key, entry["label"]), "  %s" % entry["help"],
             "  value: %s" % values[key]]
    if entry["type"] == "derived":
        missing = [k for k in options.MINOR_KEYS if values[k] != "1"]
        lines.append("  computed; off: %s" % (", ".join(missing) or "none"))
    else:
        lines.append("  default: %s" % options.default_of(entry, values))
        if entry["type"] == "int":
            lines.append("  values: %d to %d" % entry["range"])
        else:
            lines.append("  values: %s" % ", ".join(entry["choices"]))
    if entry["trees"] is not None and not entry["trees"]:
        lines.append("  no RTL tree implements 1")
    if entry["lock"]:
        lines.append("  fixed at the default: %s" % entry["lock"])
    for dep, want, when in entry["needs"]:
        state = "met" if values[dep] == want else "now %s" % values[dep]
        condition = " for %s" % ",".join(when) if when else ""
        lines.append("  needs %s = %s%s (%s)" % (dep, want, condition, state))
    users = [e["key"] for e in options.OPTIONS
             if any(dep == key for dep, _, _ in e["needs"])]
    if users:
        lines.append("  needed by: %s" % ", ".join(users))
    return "\n".join(lines)


def next_value(config, key, forward=True):
    """Change an option to its next value that is accepted.

    Returns (changed, message)."""
    entry = options.BY_KEY[key]
    if entry["type"] == "derived":
        return False, "%s is computed from the other options" % key
    current = config.values[key]
    choices = list(entry["choices"])
    if current not in choices:
        choices.append(current)
        if current.isdigit() and all(c.isdigit() for c in choices):
            choices.sort(key=int)
    start = choices.index(current)
    step = 1 if forward else -1
    refused = None
    for distance in range(1, len(choices)):
        value = choices[(start + step * distance) % len(choices)]
        errors = config.set({key: value})
        if not errors:
            return True, "%s = %s" % (key, value)
        refused = refused or errors[0]
    return False, refused or "%s has one value" % key


# --------------------------------------------------------------------- menu

class MenuApp:
    def __init__(self, stdscr, config, root):
        self.stdscr = stdscr
        self.config = config
        self.root = root
        self.modified = False
        self.status = ""

        # Section headers and options, in the table's order
        titles = dict(options.SECTIONS)
        self.rows = []
        section = None
        for entry in shown_entries():
            if entry["section"] != section:
                section = entry["section"]
                self.rows.append((titles[section], None))
            self.rows.append((entry["label"], entry))
        self.cursor = 1
        self.scroll = 0

    def change(self, forward=True):
        entry = self.rows[self.cursor][1]
        changed, self.status = next_value(self.config, entry["key"], forward)
        self.modified = self.modified or changed

    def save(self):
        try:
            path = self.config.write(self.root)
        except (options.ConfigError, OSError) as error:
            self.status = str(error).split("\n")[0]
            return
        self.modified = False
        self.status = "Saved %s" % path

    def move(self, delta):
        index = self.cursor + delta
        while 0 <= index < len(self.rows):
            if self.rows[index][1] is not None:
                self.cursor = index
                return
            index += delta

    def run(self):
        curses.curs_set(0)
        self.stdscr.keypad(True)
        if curses.has_colors():
            curses.start_color()
            curses.init_pair(1, curses.COLOR_WHITE, curses.COLOR_BLUE)
            curses.init_pair(2, curses.COLOR_BLACK, curses.COLOR_CYAN)
            curses.init_pair(3, curses.COLOR_YELLOW, curses.COLOR_BLACK)
            curses.init_pair(4, curses.COLOR_GREEN, curses.COLOR_BLACK)

        while True:
            self.draw()
            try:
                key = self.stdscr.getch()
            except KeyboardInterrupt:
                break

            if key in (ord("q"), ord("Q"), 27):
                if not self.modified or self.confirm(
                        "Configuration modified. Exit without saving? (y/n)"):
                    break
            elif key in (ord("s"), ord("S")):
                self.save()
            elif key in (ord("r"), ord("R")):
                if self.confirm("Reset all settings to defaults? (y/n)"):
                    self.config.explicit = {}
                    self.modified = True
                    self.status = "All settings reset to defaults."
            elif key in (curses.KEY_UP, ord("k")):
                self.move(-1)
            elif key in (curses.KEY_DOWN, ord("j")):
                self.move(1)
            elif key in (curses.KEY_LEFT, ord("h")):
                self.change(forward=False)
            elif key in (curses.KEY_RIGHT, ord("l"), ord(" "), 10, 13,
                         curses.KEY_ENTER):
                self.change()

    def put(self, y, x, text, attribute=0):
        height, width = self.stdscr.getmaxyx()
        if 0 <= y < height and x < width:
            try:
                self.stdscr.addstr(y, x, text[:width - x], attribute)
            except curses.error:
                pass

    def confirm(self, message):
        height, width = self.stdscr.getmaxyx()
        box_width = min(len(message) + 6, width - 4)
        window = curses.newwin(5, box_width, (height - 5) // 2,
                               (width - box_width) // 2)
        window.box()
        window.addstr(1, 2, message[:box_width - 4], curses.A_BOLD)
        window.addstr(3, max(1, (box_width - 16) // 2), "[Y]es      [N]o")
        window.refresh()
        while True:
            key = window.getch()
            if key in (ord("y"), ord("Y")):
                return True
            if key in (ord("n"), ord("N"), 27, ord("q"), ord("Q")):
                return False

    def draw(self):
        self.stdscr.erase()
        height, width = self.stdscr.getmaxyx()
        title = " %s %s" % (TITLE, "[*MODIFIED*]" if self.modified else "")
        self.put(0, 0, title.ljust(width),
                 curses.color_pair(1) | curses.A_BOLD)

        top = 2
        lines = max(1, height - 6 - top + 1)
        if self.cursor < self.scroll:
            self.scroll = self.cursor
        elif self.cursor >= self.scroll + lines:
            self.scroll = self.cursor - lines + 1

        values = self.config.values
        label_width = min(42, max(20, width - 30))
        for line, index in enumerate(range(self.scroll,
                                           min(len(self.rows),
                                               self.scroll + lines))):
            label, entry = self.rows[index]
            y = top + line
            if entry is None:
                self.put(y, 0, "  -- %s --" % label,
                         curses.color_pair(3) | curses.A_BOLD)
                continue
            value = values[entry["key"]]
            if entry["type"] == "bool":
                value = "[*]" if value == "1" else "[ ]"
            else:
                value = "<%4s>" % value
            text = "    %-*s %s" % (label_width, label[:label_width], value)
            if index == self.cursor:
                self.put(y, 0, "> " + text[2:],
                         curses.color_pair(2) | curses.A_BOLD)
            else:
                self.put(y, 0, text)

        entry = self.rows[self.cursor][1]
        self.put(height - 6, 0, "-" * width)
        self.put(height - 5, 2, "[%s] %s" % (entry["key"], entry["help"]),
                 curses.A_DIM)
        if self.status:
            self.put(height - 3, 2, self.status,
                     curses.color_pair(4) | curses.A_BOLD)
        bar = (" [Up/Down]: Move  [Space/Enter]: Change  [S]: Save  "
               "[R]: Reset  [Q]: Quit ")
        self.put(height - 1, 0, bar.ljust(width), curses.color_pair(1))
        self.stdscr.refresh()


# ------------------------------------------------------------- command line

def parse_arguments(argv):
    parser = argparse.ArgumentParser(prog="menuconfig.py",
                                     description=TITLE)
    parser.add_argument("--show", action="store_true",
                        help="print the configuration")
    parser.add_argument("--list", action="store_true",
                        help="print every option with its type, value, "
                        "default and dependencies")
    parser.add_argument("--set", metavar="KEY=VALUE", action="append",
                        help="change options; several are checked together")
    parser.add_argument("--preset", metavar="NAME",
                        help="start from config/NAME.mk")
    parser.add_argument("--save-as", metavar="NAME",
                        help="write config/NAME.mk instead of config.mk")
    parser.add_argument("--check", metavar="FILE", nargs="?", const="",
                        help="check config.mk or FILE")
    parser.add_argument("--why", metavar="KEY",
                        help="explain an option and its dependencies")
    parser.add_argument("--root", default=".",
                        help="the top directory of the sources")
    args = parser.parse_args(argv)
    changes = {}
    for item in args.set or []:
        key, separator, value = item.partition("=")
        if not separator or not key.strip():
            parser.error("--set takes KEY=VALUE, not %r" % item)
        changes[key.strip()] = value.strip()
    args.changes = changes
    return args


def warn_removed(config):
    for name in config.removed:
        print("warning: %s is not an option any more; it is ignored" % name,
              file=sys.stderr)


def run(args):
    root = args.root
    if args.check is not None:
        config = Config.load(root, args.check or None)
        warn_removed(config)
        errors = options.config_errors(config.values)
        if errors:
            raise options.ConfigError("\n".join(errors))
        print("The configuration is consistent.")
        return 0

    if args.preset:
        config = load_preset(root, args.preset)
    else:
        config = Config.load(root)
    warn_removed(config)

    if args.changes:
        errors = config.set(args.changes)
        if errors:
            raise options.ConfigError("\n".join(errors))

    if args.why:
        print(why_text(config, args.why))
    if args.list:
        print(list_text(config))
    if args.show:
        print(show_text(config))

    if args.preset or args.changes or args.save_as:
        print("Saved %s" % config.write(root, args.save_as))
        return 0
    if args.why or args.list or args.show:
        return 0
    if not (sys.stdin.isatty() and sys.stdout.isatty()):
        print(show_text(config))
        return 0
    curses.wrapper(lambda stdscr: MenuApp(stdscr, config, root).run())
    return 0


def main(argv=None):
    args = parse_arguments(sys.argv[1:] if argv is None else argv)
    try:
        return run(args)
    except (options.ConfigError, OSError) as error:
        for line in str(error).split("\n"):
            print("Error: %s" % line, file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
