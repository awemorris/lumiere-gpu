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
import textwrap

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
        lines.append("  %-36s = %-14s # %s" % (entry["key"],
                                              values[entry["key"]],
                                              entry["label"]))
    return "\n".join(lines)


def list_text(config):
    values = config.values
    lines = ["%-36s %-8s %-14s %-14s %s" % ("name", "type", "value",
                                          "default", "needs")]
    for entry in shown_entries():
        key = entry["key"]
        default = ("-" if entry["type"] == "derived"
                   else options.default_of(entry, values))
        lines.append(("%-36s %-8s %-14s %-14s %s" % (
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
    if entry["unimplemented"]:
        lines.append("  no implementation yet: %s"
                     % ", ".join(entry["unimplemented"]))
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


# --------------------------------------------------------------------- changes

_NAME = re.compile(r"\b(?:CONFIG_[A-Z0-9_]+|TARGET_PRESET|GHCI_MINOR)\b")


def labelled(message):
    """A message with the menu's names instead of the configuration's."""
    return _NAME.sub(lambda m: options.BY_KEY[m.group(0)]["label"]
                     if m.group(0) in options.BY_KEY else m.group(0), message)


def plan_change(config, key, forward=True):
    """What changing an option to its next value would do.

    Returns (kind, changes, reasons): "set" is applied at once, "cascade" also
    turns other options off and is confirmed first, "refused" changes nothing
    and says why."""
    entry = options.BY_KEY[key]
    if entry["type"] == "derived":
        return "refused", {}, ["%s is computed from the other options" % key]
    current = config.values[key]
    choices = list(entry["choices"])
    if current not in choices:
        choices.append(current)
        if current.isdigit() and all(c.isdigit() for c in choices):
            choices.sort(key=int)
    start = choices.index(current)
    step = 1 if forward else -1
    reasons = []
    for distance in range(1, len(choices)):
        value = choices[(start + step * distance) % len(choices)]
        errors = Config(config.explicit).set({key: value})
        if not errors:
            return "set", {key: value}, []
        if value == entry["off"]:
            changes = options.cascade(config.explicit, key, value)
            if (changes and len(changes) > 1
                    and not Config(config.explicit).set(changes)):
                return "cascade", changes, []
        reasons += [error for error in errors if error not in reasons]
    return "refused", {}, reasons or ["%s has one value" % key]


def next_value(config, key, forward=True):
    """Change an option to its next value that changes no other option.

    Returns (changed, message)."""
    kind, changes, reasons = plan_change(config, key, forward)
    if kind == "set":
        config.set(changes)
        return True, "%s = %s" % (key, changes[key])
    if kind == "cascade":
        return False, "%s = %s also turns off %s" % (
            key, changes[key], ", ".join(list(changes)[1:]))
    return False, reasons[0]


def unavailable(config, entry):
    """Why an option cannot be changed now, [] when it can."""
    values = config.values
    if entry["type"] == "derived":
        off = [options.BY_KEY[k]["label"] for k in options.MINOR_KEYS
               if values[k] != "1"]
        return ["computed; off: %s" % (", ".join(off) or "none")]
    if entry["lock"]:
        return ["fixed at %s: %s" % (options.default_of(entry, values),
                                     entry["lock"])]
    kind, _, reasons = plan_change(config, entry["key"])
    return [labelled(reason) for reason in reasons] if kind == "refused" else []


# --------------------------------------------------------------------- menu

class Menu:
    """The state of the menu and the lines it shows, without a terminal.

    The first level lists the sections, the second the options of one."""

    INFO_LINES = 4

    def __init__(self, config, root):
        self.config = config
        self.root = root
        self.section = None
        self.cursor = 0
        self.section_cursor = 0
        self.scroll = 0
        self.modified = False
        self.status = ""
        self.pending = None
        self.searched = ""

    def sections(self):
        used = {entry["section"] for entry in shown_entries()}
        return [item for item in options.SECTIONS if item[0] in used]

    def entries(self):
        return [entry for entry in shown_entries()
                if entry["section"] == self.section]

    def count(self):
        return len(self.sections() if self.section is None
                   else self.entries())

    def entry(self):
        """The option under the cursor, None in the list of sections."""
        return None if self.section is None else self.entries()[self.cursor]

    def move(self, delta):
        self.cursor = max(0, min(self.count() - 1, self.cursor + delta))
        self.status = ""

    def open(self):
        if self.section is None:
            self.section_cursor = self.cursor
            self.section = self.sections()[self.cursor][0]
            self.cursor = self.scroll = 0
            self.status = ""

    def back(self):
        if self.section is not None:
            self.section = None
            self.cursor = self.section_cursor
            self.scroll = 0
            self.status = ""

    def change(self, forward=True):
        """Open a section or change the option under the cursor."""
        if self.section is None:
            self.open()
            return
        key = self.entry()["key"]
        kind, changes, reasons = plan_change(self.config, key, forward)
        self.status = ""
        if kind == "set":
            self.apply(changes)
        elif kind == "cascade":
            self.pending = changes
        else:
            self.status = "Not changed: %s" % "; ".join(
                labelled(reason) for reason in reasons)

    def apply(self, changes):
        errors = self.config.set(changes)
        if errors:
            self.status = "Not changed: %s" % labelled(errors[0])
            return
        self.modified = True
        self.status = ", ".join("%s = %s" % item for item in changes.items())

    def pending_lines(self):
        """What the change that waits for an answer does."""
        keys = list(self.pending)
        lines = ["%s = %s also turns off:" % (
            options.BY_KEY[keys[0]]["label"], self.pending[keys[0]])]
        lines += ["  %s = %s" % (options.BY_KEY[key]["label"],
                                 self.pending[key]) for key in keys[1:]]
        return lines

    def answer(self, yes):
        changes, self.pending = self.pending, None
        if yes:
            self.apply(changes)

    def search(self, text):
        """Go to the next option whose name or label has `text`; an empty
        `text` repeats the last search."""
        text = (text or self.searched).strip().lower()
        if not text:
            return
        self.searched = text
        entries = shown_entries()
        if self.section is not None:
            here = entries.index(self.entry())
        else:
            first = self.sections()[self.cursor][0]
            here = next(i for i, entry in enumerate(entries)
                        if entry["section"] == first) - 1
        for distance in range(1, len(entries) + 1):
            entry = entries[(here + distance) % len(entries)]
            if (text in entry["key"].lower()
                    or text in entry["label"].lower()):
                keys = [key for key, _ in self.sections()]
                self.section_cursor = keys.index(entry["section"])
                self.section = entry["section"]
                self.cursor = self.entries().index(entry)
                self.scroll = 0
                self.status = "Found %s" % entry["key"]
                return
        self.status = "No option matches %s" % text

    def reset(self):
        self.config.explicit = {}
        self.modified = True
        self.status = "All settings reset to defaults."

    def save(self):
        try:
            path = self.config.write(self.root)
        except (options.ConfigError, OSError) as error:
            self.status = "Not saved: %s" % labelled(str(error).split("\n")[0])
            return
        self.modified = False
        self.status = "Saved %s" % path

    def title(self):
        title = TITLE
        if self.section is not None:
            title += " > " + dict(options.SECTIONS)[self.section]
        return title + (" [modified]" if self.modified else "")

    def mark(self, entry, available):
        value = self.config.values[entry["key"]]
        if entry["type"] == "bool":
            if available:
                return "[*]" if value == "1" else "[ ]"
            return "-*-" if value == "1" else "- -"
        return ("<%s>" if available else "-%s-") % value

    def rows(self):
        """(text, dim) of every line of the list."""
        if self.section is None:
            return [("  %-52s --->" % title, False)
                    for _, title in self.sections()]
        rows = []
        for entry in self.entries():
            available = not unavailable(self.config, entry)
            rows.append(("  %-17s %s" % (self.mark(entry, available),
                                         entry["label"]), not available))
        return rows

    def info(self):
        """The lines under the list: what the cursor is on."""
        if self.section is None:
            return ["Enter opens a section."]
        entry = self.entry()
        lines = [entry["key"]]
        reasons = unavailable(self.config, entry)
        return lines + (reasons or [entry["help"]])

    def help_lines(self):
        if self.section is None:
            return ["Up/Down: move.  Enter or Right: open a section or change "
                    "an option.",
                    "Space: change.  Left: the previous value.  Esc: back to "
                    "the sections.",
                    "/: search by name (empty: the next match).  S: save.  "
                    "R: reset.  Q: quit.",
                    "[*] on, [ ] off, <value>.  -*-, - - and -value- cannot "
                    "be changed now."]
        entry = self.entry()
        lines = why_text(self.config, entry["key"]).split("\n")
        reasons = unavailable(self.config, entry)
        if reasons:
            lines += ["  cannot be changed now:"]
            lines += ["    %s" % reason for reason in reasons]
        return lines

    def frame(self, height, width):
        """The screen as [(text, style)], `height` lines."""
        list_height = max(1, height - self.INFO_LINES - 5)
        if self.cursor < self.scroll:
            self.scroll = self.cursor
        elif self.cursor >= self.scroll + list_height:
            self.scroll = self.cursor - list_height + 1
        lines = [((" " + self.title()).ljust(width), "title"), ("", "normal")]
        rows = self.rows()
        for index in range(self.scroll, self.scroll + list_height):
            if index >= len(rows):
                lines.append(("", "normal"))
                continue
            text, dim = rows[index]
            style = "dim" if dim else "normal"
            if index == self.cursor:
                text = "> " + text[2:]
                style = "cursor-dim" if dim else "cursor"
            lines.append((text, style))
        lines.append(("-" * width, "normal"))
        info = []
        for text in self.info():
            info += textwrap.wrap(text, max(10, width - 4)) or [""]
        info = (info + [""] * self.INFO_LINES)[:self.INFO_LINES]
        lines += [("  " + text, "normal") for text in info]
        lines.append(("  " + self.status, "status"))
        keys = (" Space/Enter: change  Esc: back  /: search  H: help  "
                "S: save  Q: quit")
        lines.append((keys.ljust(width), "title"))
        return [(text[:width], style) for text, style in lines]


class MenuScreen:
    """Draws a Menu with curses and reads its keys."""

    def __init__(self, stdscr, menu):
        self.stdscr = stdscr
        self.menu = menu
        self.styles = {}

    def setup(self):
        try:
            curses.curs_set(0)
        except curses.error:
            pass
        self.stdscr.keypad(True)
        self.styles = {
            "normal": 0, "dim": curses.A_DIM, "title": curses.A_REVERSE,
            "cursor": curses.A_REVERSE, "cursor-dim": curses.A_REVERSE
            | curses.A_DIM, "status": curses.A_BOLD,
        }
        if curses.has_colors():
            curses.start_color()
            curses.init_pair(1, curses.COLOR_WHITE, curses.COLOR_BLUE)
            curses.init_pair(2, curses.COLOR_BLACK, curses.COLOR_CYAN)
            curses.init_pair(3, curses.COLOR_GREEN, curses.COLOR_BLACK)
            self.styles["title"] = curses.color_pair(1) | curses.A_BOLD
            self.styles["cursor"] = curses.color_pair(2) | curses.A_BOLD
            self.styles["cursor-dim"] = curses.color_pair(2)
            self.styles["status"] = curses.color_pair(3) | curses.A_BOLD

    def put(self, y, x, text, attribute=0):
        height, width = self.stdscr.getmaxyx()
        if 0 <= y < height and x < width:
            try:
                self.stdscr.addstr(y, x, text[:width - x], attribute)
            except curses.error:
                pass

    def draw(self):
        self.stdscr.erase()
        height, width = self.stdscr.getmaxyx()
        for y, (text, style) in enumerate(self.menu.frame(height, width)):
            self.put(y, 0, text, self.styles[style])
        self.stdscr.refresh()

    def confirm(self, lines):
        """Show the lines and a question; True for y."""
        height, width = self.stdscr.getmaxyx()
        room = max(1, height - 6)
        if len(lines) > room:
            lines = lines[:room - 1] + ["  ... and %d more"
                                        % (len(lines) - room + 1)]
        lines = lines + ["", "Continue? (y/n)"]
        box_width = max(10, min(max(len(t) for t in lines) + 4, width))
        box_height = min(len(lines) + 2, height)
        window = curses.newwin(box_height, box_width,
                               (height - box_height) // 2,
                               (width - box_width) // 2)
        window.box()
        for y, text in enumerate(lines[:box_height - 2]):
            try:
                window.addstr(y + 1, 2, text[:box_width - 4])
            except curses.error:
                pass
        window.refresh()
        while True:
            key = window.getch()
            if key in (ord("y"), ord("Y")):
                return True
            if key in (ord("n"), ord("N"), 27, ord("q"), ord("Q")):
                return False

    def show_help(self):
        height, width = self.stdscr.getmaxyx()
        lines = []
        for text in self.menu.help_lines():
            indent = " " * (len(text) - len(text.lstrip()))
            lines += textwrap.wrap(text, max(10, width - 2),
                                   subsequent_indent=indent + "  ") or [""]
        top = 0
        page = max(1, height - 2)
        while True:
            self.stdscr.erase()
            for y, text in enumerate(lines[top:top + page]):
                self.put(y, 1, text)
            self.put(height - 1, 0, " Up/Down: scroll  any other key: back"
                     .ljust(width), self.styles["title"])
            self.stdscr.refresh()
            key = self.stdscr.getch()
            if key == curses.KEY_UP:
                top = max(0, top - 1)
            elif key == curses.KEY_DOWN:
                top = max(0, min(len(lines) - page, top + 1))
            else:
                return

    def ask(self, prompt):
        """Read one line at the bottom of the screen."""
        height, width = self.stdscr.getmaxyx()
        self.put(height - 2, 0, ("  " + prompt).ljust(width))
        curses.echo()
        try:
            text = self.stdscr.getstr(height - 2, len(prompt) + 2, 60)
        finally:
            curses.noecho()
        return text.decode("utf-8", errors="replace")

    def quit(self):
        return not self.menu.modified or self.confirm(
            ["Configuration modified.  Exit without saving."])

    def key(self, key):
        """Handle one key; False to leave the menu."""
        menu = self.menu
        height = self.stdscr.getmaxyx()[0]
        page = max(1, height - menu.INFO_LINES - 5)
        if key in (ord("q"), ord("Q")):
            return not self.quit()
        if key == 27:
            if menu.section is None:
                return not self.quit()
            menu.back()
        elif key in (curses.KEY_BACKSPACE, 127, 8):
            menu.back()
        elif key in (ord("s"), ord("S")):
            menu.save()
        elif key in (ord("h"), ord("H")):
            self.show_help()
        elif key == ord("/"):
            menu.search(self.ask("Search: "))
        elif key in (ord("r"), ord("R")):
            if self.confirm(["Reset all settings to the defaults."]):
                menu.reset()
        elif key in (curses.KEY_UP, ord("k")):
            menu.move(-1)
        elif key in (curses.KEY_DOWN, ord("j")):
            menu.move(1)
        elif key == curses.KEY_PPAGE:
            menu.move(-page)
        elif key == curses.KEY_NPAGE:
            menu.move(page)
        elif key == curses.KEY_HOME:
            menu.move(-menu.count())
        elif key == curses.KEY_END:
            menu.move(menu.count())
        elif key == curses.KEY_LEFT:
            if menu.section is not None:
                menu.change(forward=False)
        elif key in (curses.KEY_RIGHT, ord(" "), 10, 13, curses.KEY_ENTER):
            menu.change()
        if menu.pending is not None:
            menu.answer(self.confirm(menu.pending_lines()))
        return True

    def run(self):
        self.setup()
        while True:
            self.draw()
            try:
                if not self.key(self.stdscr.getch()):
                    break
            except KeyboardInterrupt:
                break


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
    os.environ.setdefault("ESCDELAY", "25")
    curses.wrapper(
        lambda stdscr: MenuScreen(stdscr, Menu(config, root)).run())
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
