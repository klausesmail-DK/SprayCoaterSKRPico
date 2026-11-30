"""Draw the keypad card, from the key map itself.

    python packaging/make_keycard.py        -> docs/keycard.svg

Printable at A5. Open the SVG in a browser and print it, or print the PDF
beside it.

Generated rather than drawn, because the card is only useful while it is
true: this map changed three times on the day it was written, and a card
taped to a machine is the last thing anyone thinks to update. Reading
PAD_KEYCODES means the card is wrong only if the program is.
"""

from __future__ import annotations

import sys
import textwrap
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from spray_stage.keypad import ENTER_KEYCODE, PAD_KEYCODES  # noqa: E402

# The pad as it sits on the desk: (keycode, legend, column, row, wide, tall).
# Column and row are 1-based from the top left. NumLock and BackSpace carry
# no numpad keycode, so they are named and left blank.
LAYOUT = [
    (144, "Num\nLock", 1, 1, 1, 1),
    (111, "/", 2, 1, 1, 1),
    (106, "*", 3, 1, 1, 1),
    (109, "−", 4, 1, 1, 1),
    (103, "7", 1, 2, 1, 1),
    (104, "8", 2, 2, 1, 1),
    (105, "9", 3, 2, 1, 1),
    (107, "+", 4, 2, 1, 1),
    (100, "4", 1, 3, 1, 1),
    (101, "5", 2, 3, 1, 1),
    (102, "6", 3, 3, 1, 1),
    (8, "Back\nSpace", 4, 3, 1, 1),
    (97, "1", 1, 4, 1, 1),
    (98, "2", 2, 4, 1, 1),
    (99, "3", 3, 4, 1, 1),
    (ENTER_KEYCODE, "Enter", 4, 4, 1, 2),
    (96, "0", 1, 5, 2, 1),
    (110, ".", 3, 5, 1, 1),
]

WORDS = {
    "run": "RUN",
    "ctrl_run": "Ctrl RUN",
    "stop": "STOP",
    "home": "HOME",
    "jog_Y+": "jog  Y ↑",
    "jog_Y-": "jog  Y ↓",
    "jog_X-": "jog  X ←",
    "jog_X+": "jog  X →",
    "step_up": "step  +",
    "step_down": "step  −",
    "cup": "GO TO CUP",
}

W, H = 148.0, 210.0          # A5 portrait, millimetres
KW, KH, GAP = 27.0, 22.0, 2.6
LEFT = (W - (4 * KW + 3 * GAP)) / 2
TOP = 40.0

INK, FAINT, FILL, LIVE = "#111111", "#9a9a9a", "#f2f2f2", "#dfe8f3"

# Helvetica averages about half the point size per character, so a line fits
# roughly (width / (0.5 * size)) of them. Wrapping to that rather than
# trimming the words means the card survives the next edit to the text - the
# first draft of this ran two lines off the page.
def fits(width_mm: float, size: float) -> int:
    return max(8, int(width_mm / (0.5 * size)))


def esc(s: str) -> str:
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def build() -> str:
    out = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}mm" '
        f'height="{H}mm" viewBox="0 0 {W} {H}">',
        '<style>text{font-family:Helvetica,Arial,sans-serif;fill:#111}</style>',
        f'<rect width="{W}" height="{H}" fill="#ffffff"/>',
        f'<text x="{LEFT}" y="18" font-size="7" font-weight="700">'
        f'Spray Stage — keypad</text>',
    ]
    sub = ("NumLock must be ON. If nothing happens, press Esc or click the "
           "window background.")
    for i, line in enumerate(textwrap.wrap(sub, fits(W - 2 * LEFT, 3.3))):
        out.append(f'<text x="{LEFT}" y="{25 + i * 4.4:.2f}" font-size="3.3" '
                   f'fill="{FAINT}">{esc(line)}</text>')

    for code, legend, col, row, wide, tall in LAYOUT:
        x = LEFT + (col - 1) * (KW + GAP)
        y = TOP + (row - 1) * (KH + GAP)
        w = wide * KW + (wide - 1) * GAP
        h = tall * KH + (tall - 1) * GAP
        action = PAD_KEYCODES.get(code)
        out.append(
            f'<rect x="{x:.2f}" y="{y:.2f}" width="{w:.2f}" height="{h:.2f}" '
            f'rx="2.5" fill="{LIVE if action else FILL}" '
            f'stroke="{INK if action else FAINT}" stroke-width="0.4"/>')
        for i, line in enumerate(legend.split("\n")):
            out.append(
                f'<text x="{x + 2.6:.2f}" y="{y + 6 + i * 4:.2f}" '
                f'font-size="3.6" fill="{INK if action else FAINT}">'
                f'{esc(line)}</text>')
        if action:
            out.append(
                f'<text x="{x + w / 2:.2f}" y="{y + h - 5:.2f}" '
                f'font-size="4.2" font-weight="700" text-anchor="middle">'
                f'{esc(WORDS.get(action, action))}</text>')
        elif code == ENTER_KEYCODE:
            out.append(
                f'<text x="{x + w / 2:.2f}" y="{y + h - 5:.2f}" '
                f'font-size="3.2" text-anchor="middle" fill="{FAINT}">'
                f'not used</text>')

    notes = [
        ("Arrows", "tap = one step · hold = keep moving, stops when you "
                   "let go"),
        ("+  −", "change the step: 0.1 / 1 / 10 mm"),
        ("Enter", "unused — Windows cannot tell it from the main keyboard, "
                  "and Enter anywhere would start a run"),
        ("STOP", "a convenience, not a safety device: it needs the window "
                 "in front"),
    ]
    y = TOP + 5 * (KH + GAP) + 8
    body_x = LEFT + 20
    for head, body in notes:
        out.append(f'<text x="{LEFT}" y="{y:.2f}" font-size="3.3" '
                   f'font-weight="700">{esc(head)}</text>')
        for line in textwrap.wrap(body, fits(W - LEFT - body_x, 3.3)):
            out.append(f'<text x="{body_x}" y="{y:.2f}" font-size="3.3">'
                       f'{esc(line)}</text>')
            y += 4.4
        y += 1.4
    out.append('</svg>')
    return "\n".join(out)


def main() -> int:
    dest = Path(__file__).resolve().parent.parent / "docs" / "keycard.svg"
    dest.parent.mkdir(exist_ok=True)
    dest.write_text(build(), encoding="utf-8")
    print(f"wrote {dest}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
