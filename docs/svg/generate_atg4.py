#!/usr/bin/env python3
"""
generate_atg4.py

Writes the two block diagrams of the ATG4 structure (spec/atg4.md):
1. atg4_one_fpc.svg       one FPC and one STC, section 1.2
2. atg4_several_gpcs.svg  two GPCs, section 8.1
"""

import os
import xml.etree.ElementTree
from html import escape

OUTPUT = os.path.dirname(os.path.abspath(__file__))

# Line colors: the links to the STC, inside an STC or STG, link (4), the memory, inside an FPC.
COLOR = {"link": "#1f5fbf", "shader": "#6a4bb0", "pixel": "#c62828", "memory": "#1a7f4b", "fixed": "#b8650a"}
FIXED_FILL = "#fdf3e1"
SHADER_FILL = "#f3effb"
MEMORY_FILL = "#e6f4ec"
CONTROL_FILL = "#e8eefb"
FONT = "-apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, 'Helvetica Neue', Arial, sans-serif"


class Diagram:
    """The elements of one SVG file."""

    def __init__(self, width, height, title):
        self.width = width
        self.height = height
        self.title = title
        self.items = []

    def text(self, x, y, value, size=17, weight=400, fill="#334455", anchor="start"):
        self.items.append(
            f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{weight}" fill="{fill}" '
            f'text-anchor="{anchor}">{escape(value)}</text>')

    def box(self, x, y, w, h, name, lines=(), fill="#ffffff", stroke="#333344", size=22):
        self.items.append(
            f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="10" fill="{fill}" stroke="{stroke}" stroke-width="2.5"/>')
        top = y + h / 2 + 8 - len(lines) * 10.5
        self.text(x + w / 2, top, name, size, 700, "#112233", "middle")
        for index, line in enumerate(lines):
            self.text(x + w / 2, top + 23 + index * 21, line, 16, 400, "#444455", "middle")

    def group(self, x, y, w, h, name, fill, stroke, name_x=18):
        self.items.append(
            f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="16" fill="{fill}" stroke="{stroke}" stroke-width="3"/>')
        self.text(x + name_x, y + 30, name, 20, 700, stroke)

    def line(self, points, kind, width=5, both=False):
        path = "M" + " L".join(f"{x} {y}" for x, y in points)
        start = f' marker-start="url(#{kind}-start)"' if both else ""
        self.items.append(
            f'<path d="{path}" fill="none" stroke="{COLOR[kind]}" stroke-width="{width}" '
            f'marker-end="url(#{kind}-end)"{start}/>')

    def save(self, name):
        markers = ""
        for kind, color in COLOR.items():
            size = 26 if kind == "pixel" else 17
            for end, ref, shape in (("end", 9, "M0 0L10 5L0 10z"), ("start", 1, "M10 0L0 5L10 10z")):
                markers += (
                    f'<marker id="{kind}-{end}" viewBox="0 0 10 10" refX="{ref}" refY="5" markerWidth="{size}" '
                    f'markerHeight="{size}" markerUnits="userSpaceOnUse" orient="auto"><path d="{shape}" fill="{color}"/></marker>\n')
        body = "\n".join(self.items)
        svg = (
            f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {self.width} {self.height}" width="{self.width}" '
            f'height="{self.height}" font-family="{FONT}" role="img">\n<title>{escape(self.title)}</title>\n'
            f'<defs>\n{markers}</defs>\n<rect width="{self.width}" height="{self.height}" fill="#ffffff"/>\n{body}\n</svg>\n')
        xml.etree.ElementTree.fromstring(svg)
        with open(os.path.join(OUTPUT, name), "w", encoding="utf-8") as output:
            output.write(svg)
        print(f"wrote {name}")


def one_fpc():
    """One FPC and one STC, as in the XCKU5P builds."""
    d = Diagram(1600, 1130, "ATG4: one FPC and one STC (XCKU5P)")
    fixed, shader, memory = COLOR["fixed"], COLOR["shader"], COLOR["memory"]
    d.text(40, 46, d.title, 30, 700, "#112233")
    d.box(40, 72, 1520, 58, "CP / CPU", fill=CONTROL_FILL)
    d.text(1540, 108, "state, kicks, busy, faults: to every complex", 16, anchor="end")

    # The fixed pipeline.
    d.group(40, 165, 1520, 335, "FPC (Fixed Pipeline Complex)", FIXED_FILL, fixed)
    d.box(80, 225, 190, 100, "VF", ["vertex fetch", "primitive assembly"])
    d.box(420, 225, 240, 100, "RX front", ["clip, cull"])
    d.box(800, 225, 260, 100, "RX back", ["setup, scan, interpolation"])
    d.box(1260, 225, 250, 100, "ROP", ["depth, stencil, color"])
    d.box(420, 385, 240, 90, "PT", ["vertex shader outputs"])
    d.line([(270, 275), (420, 275)], "fixed")
    d.text(343, 262, "primitives", 16, 700, fixed, "middle")
    d.line([(660, 275), (800, 275)], "fixed")
    d.text(728, 262, "primitives", 16, 700, fixed, "middle")
    d.line([(1060, 275), (1260, 275)], "fixed", both=True)
    d.text(1160, 240, "order numbers,", 16, 700, fixed, "middle")
    d.text(1160, 262, "early depth tests", 16, 700, fixed, "middle")
    d.line([(540, 385), (540, 325)], "fixed")
    d.text(556, 362, "positions", 16, 700, fixed)
    d.line([(660, 430), (880, 430), (880, 325)], "fixed")
    d.text(690, 418, "varyings", 16, 700, fixed)
    d.text(690, 454, "(fixed latency, 3 cycles)", 16)

    # The shader and texture complex.
    d.group(40, 640, 1190, 220, "STC (Shader/Texture Complex)", SHADER_FILL, shader, 725)
    d.box(80, 695, 640, 130, "SU", ["warps, ALUs, registers, D$, I$"], stroke=shader)
    d.box(930, 695, 260, 130, "TU", ["texture cache, filter"], stroke=shader)
    d.line([(720, 760), (930, 760)], "shader", both=True)
    d.text(825, 745, "direct", 16, 700, shader, "middle")

    # The four links.
    link, pixel = COLOR["link"], COLOR["pixel"]
    d.line([(130, 325), (130, 695)], "link")
    d.text(144, 560, "(1) VF \u2192 SU", 17, 700, link)
    d.text(144, 582, "vertex inputs", 16)
    d.line([(960, 325), (960, 600), (400, 600), (400, 695)], "link")
    d.text(974, 560, "(2) RX \u2192 SU", 17, 700, link)
    d.text(974, 582, "fragment inputs", 16)
    d.line([(500, 695), (500, 475)], "link")
    d.text(514, 560, "(3) SU \u2192 PT", 17, 700, link)
    d.text(514, 582, "vertex outputs (write only)", 16)
    d.line([(700, 695), (700, 622), (1385, 622), (1385, 325)], "pixel", 8)
    d.text(1370, 560, "(4) SU \u2192 ROP", 17, 700, pixel, "end")
    d.text(1370, 582, "color, depth, coverage (widest)", 16, anchor="end")
    d.text(1250, 690, "Links (1) to (4) are independent.", 16, 700)
    d.text(1250, 714, "Each is registered at the", 16)
    d.text(1250, 736, "boundary of each complex.", 16)

    # The memory.
    d.box(40, 930, 1520, 58, "Memory NoC (a ring on the XCKU5P)", fill=MEMORY_FILL, stroke=memory)
    d.line([(1530, 500), (1530, 930)], "memory", both=True)
    d.text(1514, 880, "one port of the FPC", 16, 700, memory, "end")
    d.text(1514, 902, "(VF and ROP, arbitrated)", 16, anchor="end")
    d.line([(400, 860), (400, 930)], "memory", both=True)
    d.text(416, 901, "memory of SU and TU", 16, 700, memory)
    d.box(40, 1030, 220, 70, "BLT", ["copy, fill"])
    d.box(300, 1030, 220, 70, "DC", ["display"])
    memory_controller(d, 560, 1030, 660, 70)
    d.box(1290, 1030, 270, 70, "DRAM", fill=MEMORY_FILL, stroke=memory)
    d.line([(1220, 1065), (1290, 1065)], "memory", both=True)
    for x in (150, 410, 890):
        d.line([(x, 988), (x, 1030)], "memory", both=True)
    d.save("atg4_one_fpc.svg")


def memory_controller(d, x, y, w, h):
    """The MC, with the atomic unit in front of the last-level cache."""
    memory = COLOR["memory"]
    d.items.append(
        f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="10" fill="{MEMORY_FILL}" stroke="{memory}" stroke-width="2.5"/>')
    d.text(x + 24, y + h / 2 + 8, "MC", 22, 700, "#112233")
    d.box(x + 90, y + 11, 220, h - 22, "ATOM (atomics)", stroke=memory, size=18)
    d.box(x + 340, y + 11, w - 360, h - 22, "LLC (cache, optional)", stroke=memory, size=18)


def several_gpcs():
    """Two GPCs; the second one is the mirror image of the first."""
    d = Diagram(2000, 1230, "ATG4 with several GPCs (large FPGAs, ASICs, chiplets; two shown)")
    fixed, shader, memory = COLOR["fixed"], COLOR["shader"], COLOR["memory"]
    d.text(40, 46, d.title, 30, 700, "#112233")
    d.box(40, 72, 1920, 58, "CP / CPU", fill=CONTROL_FILL)
    d.text(1940, 108, "draws go to the FPCs in turn", 17, anchor="end")
    for number, left in enumerate((40, 1140)):
        gpc(d, number, left, number == 1)

    # The network of the primitives.
    d.box(885, 330, 230, 200, "", fill="#fff7ea", stroke=fixed)
    d.text(1000, 388, "Primitive", 22, 700, "#112233", "middle")
    d.text(1000, 416, "network", 22, 700, "#112233", "middle")
    d.text(1000, 450, "positions, varyings,", 16, anchor="middle")
    d.text(1000, 472, "mask of destinations", 16, anchor="middle")

    # The memory.
    d.box(40, 1010, 1920, 62, "Memory NoC", fill=MEMORY_FILL, stroke=memory)
    d.box(40, 1115, 260, 64, "BLT")
    d.box(340, 1115, 260, 64, "DC")
    memory_controller(d, 640, 1115, 900, 64)
    d.box(1610, 1115, 350, 64, "DRAM", fill=MEMORY_FILL, stroke=memory)
    d.line([(1540, 1147), (1610, 1147)], "memory", both=True)
    for x in (170, 470, 1090):
        d.line([(x, 1072), (x, 1115)], "memory", both=True)
    d.text(40, 1212, "(1) VF \u2192 SU, (2) RX \u2192 SU, (3) SU \u2192 PT, (4) SU \u2192 ROP (as wide as ROP takes). "
           "A GPC with a single STC has no STG: the links go to the STC.", 17)
    d.save("atg4_several_gpcs.svg")


def gpc(d, number, left, mirror):
    """One GPC: an FPC above its STG."""
    width = 820
    fixed, shader, memory = COLOR["fixed"], COLOR["shader"], COLOR["memory"]

    def place(x, w=0):
        return left + width - x - w if mirror else left + x

    def places(points):
        return [(place(x), y) for x, y in points]

    d.items.append(
        f'<rect x="{left}" y="160" width="{width}" height="800" rx="20" fill="#fafbfc" stroke="#5b6472" stroke-width="3"/>')
    d.text(left + 20, 192, f"GPC {number} (Graphics Processor Complex)", 21, 700, "#444455")

    # The FPC.
    d.group(left + 20, 205, 780, 365, f"FPC {number}", FIXED_FILL, fixed)
    d.box(place(40, 120), 285, 120, 90, "VF")
    d.box(place(220, 180), 285, 180, 90, "RX front", ["clip, find the tiles"])
    d.box(place(440, 150), 285, 150, 90, "RX back", ["its own tiles"])
    d.box(place(645, 135), 285, 135, 90, "ROP", ["its own tiles"])
    d.box(place(220, 180), 455, 180, 80, "PT", ["vertex outputs"])
    d.box(place(430, 180), 455, 180, 80, "Draw order", ["one FIFO per FPC"])
    d.line(places([(160, 330), (220, 330)]), "fixed", 4)
    d.line(places([(590, 330), (645, 330)]), "fixed", 4, True)
    d.line(places([(290, 455), (290, 375)]), "fixed", 4)
    d.line(places([(370, 375), (370, 415), (480, 415), (480, 455)]), "fixed")
    d.text(place(425), 405, "to itself", 15, 700, fixed, "middle")
    d.line(places([(550, 455), (550, 375)]), "fixed")
    d.line(places([(310, 285), (310, 258), (865, 258), (865, 330)]), "fixed", 6)
    d.text(place(560), 250, "to other FPCs", 16, 700, fixed, "middle")
    d.line(places([(880, 500), (610, 500)]), "fixed", 6)

    # The STG.
    d.group(left + 20, 700, 780, 240, f"STG {number} (Shader/Texture Group)", SHADER_FILL, shader)
    for index in range(4):
        d.box(left + 45 + index * 185, 742, 170, 74, f"STC {index}", ["SU + TU"], stroke=shader, size=20)
        d.line([(left + 130 + index * 185, 816), (left + 130 + index * 185, 862)], "shader", 4, True)
    d.box(left + 45, 862, 725, 58, "L2 (textures, instructions, constants, shader reads)", stroke=shader, size=19)

    # The four links.
    links = (
        ("(1)", [(100, 375), (100, 700)], "link", 5, 112),
        ("(3)", [(310, 700), (310, 535)], "link", 5, 322),
        ("(2)", [(575, 375), (575, 425), (630, 425), (630, 610), (520, 610), (520, 700)], "link", 5, 532),
        ("(4)", [(712, 700), (712, 375)], "pixel", 8, 726))
    for name, points, kind, line_width, x in links:
        d.line(places(points), kind, line_width)
        d.text(place(x - 24) if mirror else place(x), 660, name, 19, 700, COLOR[kind])

    # The two ports to the memory.
    inner, outer = (790, 812) if mirror else (30, 8)
    d.line([(left + inner, 570), (left + inner, 690), (left + outer, 690), (left + outer, 1010)], "memory", 5, True)
    d.text(left + (800 if mirror else 20), 985, "port of the FPC", 16, 700, memory, "end" if mirror else "start")
    d.line([(left + 410, 940), (left + 410, 1010)], "memory", 5, True)
    d.text(left + 426, 985, "port of the STG", 16, 700, memory)


if __name__ == "__main__":
    one_fpc()
    several_gpcs()
