# Spray Coater — SKR Pico XY stage

An XY stage that sprays gradients of paint onto microscope slides. Two
motors drive the Y gantry in lockstep, one drives the X crossbeam, and
there is no Z: the spray standoff is fixed and set by hand.

The GUI and recipe planner came from the Shapeoko spray program; the
machine under them is new.

## Running it

    ./run.sh            # creates .venv on first run, then launches the GUI
    ./push.sh           # copies the firmware to the Pico and resets it
    ./check.sh          # what is on the board; does the firmware import
    ./reset.sh          # restart it so serve() owns the serial line

The first `./run.sh` builds the virtualenv and installs pyserial and
mpremote, so it takes a minute. After that it is immediate.

`mpremote` sends Ctrl-C when it attaches, which stops `serve()`, and nothing
starts it again by itself. So after any board command other than a reset -
`check.sh` included - run `./reset.sh`. The symptom otherwise is a GUI that
opens the port and then gets no reply, which reads as a dead board.

On **Windows**, `run.bat` does what `run.sh` does, and the board commands are
the same code rather than a parallel set of scripts:

    .\run.bat
    .venv\Scripts\python -m spray_stage.board push
    .venv\Scripts\python -m spray_stage.board check
    .venv\Scripts\python -m spray_stage.board reset

The leading `.\` is for PowerShell, which does not run anything from the
current directory without being told where it is. In `cmd` plain `run.bat`
works too.

A desktop shortcut, once the virtualenv exists:

    .\packaging\make_windows_shortcut.ps1

That puts "Spray Stage" on the Desktop. It runs the code where it sits, so a
`git pull` takes effect the next time you double-click — which a packaged
.exe would not, since it freezes whatever the code was on the day it was
built. It launches without a console window; if the GUI ever fails to appear,
run `.\run.bat` instead, which keeps its console and shows the traceback.

Nothing else differs. Python 3.11+ from python.org (the installer brings the
Tkinter the GUI needs), the board appears as `COMn` instead of
`/dev/cu.usbmodem101`, and the port chooser finds it by USB vendor ID, which
is the one marking every platform agrees on. Add a port to any board command
to skip the search: `... board push COM5`.

## Keypad

A plain USB numpad runs the machine while you are looking at the slide rather
than at the screen. Nothing to install: plug it in.

| key | does |
| --- | --- |
| `/` | RUN |
| `*` | Ctrl RUN |
| `0` | STOP |
| `7` | HOME |
| `8 2 4 6` | jog Y+ Y− X− X+ — tap for one step, hold to keep moving |
| `+` `−` | bigger / smaller jog step |
| `.` | go to cup |

The arrows behave exactly like the on-screen jog pad: a tap is one step, and
holding past a fifth of a second becomes a continuous move that stops when
you let go. Letting go is not gated on anything — if the window loses focus
mid-jog, the move is stopped rather than left running to the end of travel.

RUN and Ctrl RUN sit at opposite ends of the pad on purpose. Both start
motion and both cost a slide, so the distance between the keys is what stops
a wrong press — it does more than a confirmation dialog would.

On Windows the pad is recognised by key *code*, not key name: Tk there calls
the numpad's 8 simply `8`, the same as the main keyboard's, but the code
behind it (104 against 56) is the numpad's own and the main row never sends
it. macOS and Linux name the keys properly and are matched by name. Either
way the main keyboard is never bound.

The one exception is **Enter**, which shares its code with the main
keyboard's Enter. It is left unbound on systems that cannot tell them apart,
because Enter anywhere would otherwise start a run; the program says so when
you press it.

**NumLock must be on.** With it off, Windows folds the numpad's arrows onto
the same keys as the main keyboard's, Tk cannot tell them apart, and the pad
does nothing — the program says so rather than staying quiet. The pad's LED
shows the state.

A text box swallows the pad: while the cursor is in one, every key goes into
the text instead, which presents as a keypad that does nothing. **Esc frees
it**, and so does clicking the window's own background. The pad says so in
the log rather than staying silent, and the program starts with focus on the
window so it works from the first press.

Two things worth knowing. The keys reach the program only while its window
has focus, so a press that lands in a browser goes to the browser; **STOP is
on the pad as a convenience and is not a safety device** — that is a switch in
the motor supply. And a key that would do nothing says why in the log, rather
than leaving you pressing it harder.

A card for the wall:

    python packaging/make_keycard.py

writes `docs/keycard.svg`, A5, which any browser will print. It is drawn
from the key map itself rather than by hand, so it is wrong only if the
program is — this map changed three times on the day it was written, and a
card taped to a machine is the last thing anyone thinks to update.

`/`, `5`, `9`, `3` and NumLock are free. BackSpace is deliberately not bound:
on these pads it is a real editing key.

## Layout

| path | what it is |
| --- | --- |
| `spray_stage/spray_gui.py` | the GUI, recipe table, script mode and planner |
| `spray_stage/pico_controller.py` | serial transport; speaks GRBL up, stage dialect down |
| `spray_stage/stage.py` | travel, feeds, acceleration — the machine model |
| `spray_stage/check_recipe.py` | dry-run a recipe and print the G-code, no hardware |
| `spray_stage/migrate_recipes.py` | move Shapeoko recipes onto this bed |
| `spray_stage/board.py` | push / check / reset the firmware, any platform |
| `pico_stage/` | what runs on the board — see its own README |
| `patterns/` | recipes, already migrated |

## Coordinates

Zero is the home corner, back-right, and the work area runs **negative**
from it — the same convention the Shapeoko used, so recipes and muscle
memory carry over. Travel is X −94…−3 and Y −139…−3; homing parks at
−6, which leaves room to jog toward home afterwards.

The firmware counts *positive* millimetres from home, because that is the
natural frame for soft limits and lead distances. The sign flip happens in
`PicoController`, in two methods, and nothing above it sees a positive
coordinate.

## Limits worth knowing

| | X (crossbeam) | Y (gantry) |
| --- | --- | --- |
| travel | 91 mm | 136 mm |
| top feed without step loss | 2400 mm/min | 2400 mm/min |
| acceleration in use | 800 mm/s² | 800 mm/s² |
| homing repeatability | 0.001 mm | 0.005 mm |

2400 mm/min is a cliff, not a soft limit — 50 mm/s loses about 0.16 mm per
out-and-back. A feed above it is **refused rather than clamped**, because
clamping would flatten the fast end of a gradient and change the coating
while appearing to work. Rescale the whole recipe instead; the migrator
does this and reports the factor.

## Gradients

A gradient pass is one move, not a chain of constant-feed segments: the
firmware sweeps its step rate continuously while the move runs. Passes also
run in from before the coated span and out past it, so the acceleration
ramps land off the slide — a pass that starts and stops on the span cannot
be at the requested feed at its own ends, whatever the acceleration.

`check_recipe.py` prints exactly what will be sent:

    .venv/bin/python -m spray_stage.check_recipe patterns/2026Aug26Gradient_Thickness.json

## Tests

    .venv/bin/python -m pytest tests/ -q

130 tests, about a tenth of a second. They cover the planner, the script
language, the gradient maths and the transport's translation layer — all
pure logic, no hardware and no display. `conftest.py` stubs Tkinter where
it is missing, so the suite runs on a headless machine too.

Worth running after any edit to `spray_gui.py`, `stage.py` or
`pico_controller.py`: the things they catch — a sign flip the wrong way, a
lead distance that stops matching the firmware's, a modal `G90` that hides
a Z word from the stripper — are all faults that look fine from the GUI
and go wrong on the slide.
