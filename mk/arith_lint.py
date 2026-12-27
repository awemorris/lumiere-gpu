#!/usr/bin/env python3
"""
arith_lint.py: Checks Verilog-2005 files for bare arithmetic/shift operators
(+, -, *, /, %, <<, >>, >>>) outside parameter/localparam/bit-slice/genvar contexts.
"""
import re
import sys

STRIP_COMMENT_RE = re.compile(r"//.*?$|/\*.*?\*/", re.M | re.S)
STRIP_STR_RE = re.compile(r'"[^"]*"')
BRACKET_RE = re.compile(r"\[[^\[\]]*\]")

OP_RE = re.compile(r"(?<!<)<<(?!<)|>>>|>>|(?<!\()\*|\+(?!:)|(?<!\w)-(?!:)|(?<!/)/(?!/)|%")


def check_file(path: str) -> list[tuple[int, str]]:
    with open(path, "r", encoding="utf-8") as f:
        text = f.read()

    # Mask comments with spaces preserving newlines
    def mask(m):
        return re.sub(r"[^\n]", " ", m.group(0))

    cleaned = STRIP_STR_RE.sub('""', STRIP_COMMENT_RE.sub(mask, text))
    errors = []
    for lineno, line in enumerate(cleaned.splitlines(), 1):
        s = line.strip()
        if not s:
            continue
        if s.startswith(("parameter ", "localparam ", "for ", "for(", "`")):
            continue
        # Strip nested [...] slices
        prev = None
        while prev != s:
            prev = s
            s = BRACKET_RE.sub("[]", s)
        # Strip signed/negative literals like -1 or 'd...
        s = re.sub(r"\b\d+\s*'\s*[bdhoBDHO][0-9a-fA-F_xzXZ?]+", "LIT", s)
        # Ignore -> or (* attribute *)
        s = s.replace("(*", "ATTR_L").replace("*)", "ATTR_R")
        if OP_RE.search(s):
            errors.append((lineno, line.strip()))
    return errors


def main():
    rc = 0
    for p in sys.argv[1:]:
        errs = check_file(p)
        if errs:
            rc = 1
            for ln, txt in errs:
                print(f"{p}:{ln}: bare arithmetic/shift: {txt}")
    if rc == 0:
        print(f"arith-lint: 0 errors across {len(sys.argv) - 1} file(s)")
    sys.exit(rc)


if __name__ == "__main__":
    main()
