"""The USB numpad: which key means what, and what counts as typing.

Split out of spray_gui for the same reason stage.py was - so that anything
needing to know the key map does not have to import Tkinter to find it. The
printed key card is generated from these tables, and a card that needed a
display to draw would not be generated at all; it would be drawn by hand
once and then quietly go stale.
"""

from __future__ import annotations

# The USB numpad, for running the machine with your eyes on the slide rather
# than on the screen.
#
# Tk gives the numpad its own keysyms - KP_1, KP_Enter - separate from the
# main keyboard's number row, so nothing here can be fired by the digits
# someone types into a recipe field; only the pad sends these.
#
# Every key that has one appears twice, because NumLock decides what it
# sends: on, the key is KP_1; off, the same key is KP_End. On Windows that
# state is shared with the main keyboard and drifts without anyone touching
# it, which is how a keypad comes to work one day and not the next. Binding
# both spellings makes the pad behave the same either way.
#
# RUN and Ctrl RUN both start motion and both cost a slide, so they sit at
# opposite ends of the pad. The distance between the keys is the only thing
# that stops a wrong press, and it does more than a dialog would.
PAD_KEYS: dict[str, str] = {
    "KP_Enter": "run",
    "KP_Divide": "run",
    "KP_Multiply": "ctrl_run",
    "KP_0": "stop", "KP_Insert": "stop",
    "KP_7": "home", "KP_Home": "home",
    "KP_8": "jog_Y+", "KP_Up": "jog_Y+",
    "KP_2": "jog_Y-", "KP_Down": "jog_Y-",
    "KP_4": "jog_X-", "KP_Left": "jog_X-",
    "KP_6": "jog_X+", "KP_Right": "jog_X+",
    "KP_Add": "step_up",
    "KP_Subtract": "step_down",
    "KP_Decimal": "cup", "KP_Delete": "cup",
}

# The same keys by number, for Windows. Tk there reports the numpad digits
# by their character - '8', indistinguishable from the main keyboard's 8 -
# but keeps the numpad's own virtual key code, which the main row never
# sends: 96-110 against 48-57. So the pad is told apart by number where it
# cannot be told apart by name, and the main keyboard is still never bound.
#
# These are the codes with NumLock ON. With it off the same keys send the
# arrow block's codes instead, which is why NumLock remains the rule.
PAD_KEYCODES: dict[int, str] = {
    96: "stop",         # 0
    98: "jog_Y-",       # 2
    100: "jog_X-",      # 4
    102: "jog_X+",      # 6
    103: "home",        # 7
    104: "jog_Y+",      # 8
    106: "ctrl_run",    # *
    111: "run",         # /  - Enter cannot be bound; see ENTER_KEYCODE
    107: "step_up",     # +
    109: "step_down",   # -
    110: "cup",         # .
}

# Numpad Enter shares this code with the main keyboard's Enter, and Windows
# tells them apart only by a flag Tk does not pass on. Binding it would mean
# Enter anywhere starts a spray run, so it is left alone and explained.
ENTER_KEYCODE = 13

# A key coming up stops a jog, but not instantly: X11 sends a release and a
# press for every auto-repeat, and stopping on that would make a held key
# stutter. Waiting a moment lets the matching press call the stop off.
# Windows and macOS repeat without releasing, so there it only costs the
# millimetre or so the head travels in that time.
KEY_RELEASE_MS = 40


def pad_action(keysym: str, keycode: int) -> str | None:
    """What a keypress means to the pad, if anything.

    Two lookups, because the platforms disagree. X11 and macOS give the
    numpad its own keysyms; Windows gives it its own key codes. Name first,
    number second, and the pad is recognised on both without the main
    keyboard ever being bound on either.
    """
    action = PAD_KEYS.get(keysym)
    return action if action is not None else PAD_KEYCODES.get(keycode)


PAD_HELP = ("keypad:  / RUN  ·  * Ctrl RUN  ·  0 STOP  ·  7 HOME  ·  "
            "arrows jog, hold to keep moving  ·  +/- step  ·  . cup\n"
            "         needs NumLock ON, and focus out of a text box "
            "(Esc, or click the window background)")

# What those keys send with NumLock OFF. Windows folds the numpad's
# navigation keys onto the same virtual keys as the dedicated arrow block, so
# Tk cannot tell one from the other: the KP_ names above never arrive, the key
# falls through to ordinary text navigation, and the pad looks dead. (On X11
# they stay distinct, which is where that expectation came from.)
#
# Binding plain Up or Return to an action is not the way out - the main
# keyboard would then jog the machine, and Enter anywhere would start a run.
# So NumLock ON is the rule, and these exist only to say so.
PAD_NUMLOCK_OFF = ("Up", "Down", "Left", "Right", "Home", "End",
                   "Insert", "Delete", "Prior", "Next", "Begin", "Clear")

# Which widgets swallow a pad key instead of acting on it. With NumLock on
# the pad sends digits, so a 2 typed into Start X would otherwise land in the
# field AND jog the machine. The wheel handler takes the same precaution for
# whatever sits under the pointer.
PAD_TYPING = ("Entry", "TEntry", "Text", "TCombobox", "Spinbox", "TSpinbox")


# Widgets that are just surface: clicking one means "I am done typing", so
# focus goes back to the window and the pad comes alive. A Treeview and a
# Button are left alone - the table has its own arrow keys, and stealing
# focus from a control the operator is using would be its own surprise.
PAD_INERT = ("Canvas", "Frame", "TFrame", "Label", "TLabel",
             "Labelframe", "TLabelframe", "Tk", "Toplevel")


def pad_blocked(widget_class: str) -> bool:
    """Is focus somewhere that a pad key should be left alone in?"""
    return widget_class in PAD_TYPING


def pad_inert(widget_class: str) -> bool:
    """Is this widget mere background - so clicking it should free the pad?"""
    return widget_class in PAD_INERT
