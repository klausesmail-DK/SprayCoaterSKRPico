"""What does this keyboard actually send? Press keys, read the names.

    .venv\\Scripts\\python -m spray_stage.keyprobe        (Windows)
    .venv/bin/python -m spray_stage.keyprobe             (macOS, Linux)

Tk names keys itself, and the name is not always what the key is printed
with. A numpad 7 arrives as KP_7 or KP_Home depending on NumLock, and some
keyboards report something else again - which is exactly how a keypad
binding comes to do nothing at all, with no error anywhere to explain it.
A binding for a name the keyboard never sends is not wrong, it is just
never reached.

Each press shows the name Tk gave it, the raw keycode, and whether
spray_gui would act on it. Send the lines for the keys that do nothing and
the map can be corrected to match the hardware instead of the other way
round.
"""

from __future__ import annotations

import tkinter as tk
from tkinter import ttk

from .spray_gui import PAD_KEYS


def main() -> int:
    root = tk.Tk()
    root.title("Key probe")
    root.geometry("560x420")

    ttk.Label(
        root,
        text="Press the keypad keys. Click this window first if nothing appears.",
        padding=8,
    ).pack(anchor="w")

    out = tk.Text(root, height=20, font=("TkFixedFont", 12))
    out.pack(fill="both", expand=True, padx=8, pady=(0, 8))
    out.insert("end", "%-16s %-8s %s\n" % ("Tk name", "keycode", "spray_gui"))
    out.insert("end", "-" * 52 + "\n")

    def show(event: tk.Event) -> None:
        action = PAD_KEYS.get(event.keysym)
        out.insert("end", "%-16s %-8s %s\n"
                   % (event.keysym, event.keycode,
                      action if action else "- not bound -"))
        out.see("end")

    root.bind_all("<KeyPress>", show)
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
