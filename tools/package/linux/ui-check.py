#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Use the Linux app as a person does, and check what comes of it.

    tools/package/linux/ui-check.py APP [ARGUMENTS]

APP is the built program, the AppImage (with --appimage-extract-and-run) or
`flatpak run ID`. The script starts its own D-Bus session and virtual display,
presses keys, menus and dialogs while the pointer moves, and reads what the app
says about itself through AT-SPI. It fails at the first effect that does not
come, when the app ends, or when it prints a panic. It prints its steps; a
failure adds what the app printed and saves a picture of the display in
$UI_CHECK_OUT (else the temporary folder).

The run is in the small room of scenes/dock-room.json, unless APP is a Flatpak
or has a --scene of its own: without a graphics processor the house takes so
long to draw that each question about the window waits for a frame.

Needs: xorg-x11-server-Xvfb xorg-x11-xauth xdotool dbus-daemon at-spi2-core
python3-gobject ImageMagick (ui-check-podman.sh installs them in a container).
The keys are those of gui/shared/data/shortcuts.json and the words those of
gui/strings/en.toml, so neither is written here.
"""
import ctypes
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
# In the run inside the session: the caller's stdout and stderr, and the file
# that has what the session prints.
INSIDE = "UI_CHECK_INSIDE"

if len(sys.argv) < 2:
    sys.exit(f"usage: {sys.argv[0]} APP [ARGUMENTS]")
if INSIDE not in os.environ:
    # A Wayland session of the caller would hide the window from xdotool.
    os.environ.pop("WAYLAND_DISPLAY", None)
    if "XDG_RUNTIME_DIR" not in os.environ:
        os.environ["XDG_RUNTIME_DIR"] = tempfile.mkdtemp(prefix="ui-check-runtime-")
    os.environ.update(GTK_A11Y="atspi", LANGUAGE="en", LANG="C.UTF-8", LC_ALL="C.UTF-8")
    # Without a graphics processor GTK draws its widgets several times faster
    # this way than through OpenGL; the 3D views are OpenGL either way.
    os.environ.setdefault("GSK_RENDERER", "cairo")
    # What the session's services print, portals above all, says nothing about
    # the app: it is shown only if the run inside never starts.
    out, errors = os.dup(1), os.dup(2)
    with tempfile.NamedTemporaryFile("w", prefix="ui-check-session-", delete=False) as session:
        os.environ[INSIDE] = f"{out} {errors} {session.name}"
        ended = subprocess.run([
            "dbus-run-session", "--", "xvfb-run", "-a", "-s", "-screen 0 1600x1000x24",
            sys.executable, os.path.abspath(__file__), *sys.argv[1:]],
            stdout=session, stderr=session, pass_fds=(out, errors)).returncode
    if os.path.exists(session.name):
        sys.stderr.write(Path(session.name).read_text(errors="replace")[-4000:])
        os.unlink(session.name)
    sys.exit(ended)
out, errors, session_log = os.environ[INSIDE].split(" ", 2)
os.dup2(int(out), 1)
os.dup2(int(errors), 2)
os.unlink(session_log)

import gi  # noqa: E402

gi.require_version("Atspi", "2.0")
from gi.repository import Atspi, GLib  # noqa: E402

STRINGS = tomllib.loads((ROOT / "gui/strings/en.toml").read_text())
SHORTCUTS = {c["command"]: c for c in json.loads((ROOT / "gui/shared/data/shortcuts.json").read_text())["commands"]}
STARTED = time.monotonic()


def word(table, key):
    """The text GNOME shows for a string."""
    value = STRINGS[table][key]
    return value if isinstance(value, str) else value.get("linux") or value.get("title") or value["text"]


def keys(command):
    """The xdotool name of a command's keys on Linux."""
    entry = SHORTCUTS[command]
    modifiers = {"control": "ctrl", "shift": "shift", "alt": "alt"}
    names = {"space": "space", "right": "Right", "period": "period", "comma": "comma", "plus": "plus",
             "minus": "minus", "question": "question", "f10": "F10"}
    held = [modifiers[m] for m in entry["linux"]]
    return "+".join(held + [names.get(entry["key"], entry["key"])])


def xdotool(*args):
    return subprocess.run(["xdotool", *map(str, args)], capture_output=True, text=True, timeout=10).stdout.strip()


# The app and its log.
log = tempfile.NamedTemporaryFile("w+", prefix="ui-check-", suffix=".log", delete=False)
# A home of its own: no settings of whoever runs this, and none left behind.
home = tempfile.TemporaryDirectory(prefix="ui-check-home-")
environment = dict(os.environ)
if sys.argv[1] != "flatpak":
    environment.update(HOME=home.name, XDG_CONFIG_HOME=f"{home.name}/.config")
command = sys.argv[1:]
if command[0] != "flatpak" and "--scene" not in command:
    command += ["--scene", str(ROOT / "scenes/dock-room.json")]
app = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, env=environment)


def printed():
    return Path(log.name).read_text(errors="replace")


def fail(why):
    print(f"FAIL ({time.monotonic() - STARTED:.0f} s): {why}", file=sys.stderr)
    print("--- the app's output ---\n" + printed()[-4000:], file=sys.stderr)
    picture = Path(os.environ.get("UI_CHECK_OUT") or tempfile.gettempdir()) / "ui-check-failure.png"
    if shutil.which("import") and subprocess.run(["import", "-window", "root", picture], timeout=30).returncode == 0:
        print(f"--- picture of the display: {picture}", file=sys.stderr)
    app.kill()
    sys.exit(1)


def healthy():
    if "panicked at" in printed():
        fail("the app printed a panic")
    if app.poll() is not None:
        fail(f"the app ended with {app.returncode}")


def until(what, probe, seconds=10):
    """The first true value of `probe`, asked again until it comes."""
    end = time.monotonic() + seconds
    while True:
        healthy()
        try:
            found = probe()
        except GLib.Error:
            # The tree changed while it was read.
            found = None
        if found:
            return found
        if time.monotonic() > end:
            fail(f"no {what} within {seconds} s")
        time.sleep(0.1)


# The accessibility tree.
def application():
    desktop = Atspi.get_desktop(0)
    for i in range(desktop.get_child_count()):
        found = desktop.get_child_at_index(i)
        if found and "sweepersim" in (found.get_name() or "").lower():
            found.set_cache_mask(Atspi.Cache.NONE)
            return found
    return None


def walk(node):
    """`node` and what is shown below it."""
    yield node
    for i in range(node.get_child_count()):
        child = node.get_child_at_index(i)
        if child and child.get_state_set().contains(Atspi.StateType.SHOWING):
            yield from walk(child)


def windows():
    root = application()
    if root is None:
        return []
    return [root.get_child_at_index(i) for i in range(root.get_child_count())]


def shown():
    for window in windows():
        if window and window.get_state_set().contains(Atspi.StateType.SHOWING):
            yield from walk(window)


def text(node):
    name = node.get_name()
    if name:
        return name
    if node.get_text_iface() is not None:
        return Atspi.Text.get_text(node, 0, -1)
    return ""


def find(name=None, role=None, matching=None):
    for node in shown():
        if role and node.get_role_name() != role:
            continue
        said = text(node)
        if (name is None or said == name) and (matching is None or re.search(matching, said)):
            return node
    return None


# A walk through the whole tree takes seconds where each answer waits for a
# frame: nodes that are asked over and over are looked for once.
STATUS = re.compile(r"(.+?)\s+·\s+T\+\s*(\d+):(\d\d)\.(\d{3})")
status_bar = None


def status():
    """The phase and the virtual milliseconds of the status bar."""
    global status_bar
    found = status_bar and STATUS.match(text(status_bar))
    if not found:
        status_bar = next((n for n in shown() if STATUS.match(text(n))), None)
        found = status_bar and STATUS.match(text(status_bar))
    if not found:
        return None
    return found[1], (int(found[2]) * 60 + int(found[3])) * 1000 + int(found[4])


def clock():
    """The virtual milliseconds, -1 while the status bar tells none."""
    now = status()
    return now[1] if now else -1


def phase(wanted, seconds=20):
    def probe():
        now = status()
        return now if now and now[0] == word("phase", wanted) else None
    return until(f"phase {word('phase', wanted)} (now {status()})", probe, seconds)


def clock_stands():
    # A pause lands a moment after the status bar names it.
    time.sleep(0.5)
    before = status()
    time.sleep(0.8)
    after = status()
    if before != after:
        fail(f"the clock of a paused run went from {before} to {after}")
    return after[1]


# The display.
class Display:
    """What xdotool cannot tell: the mapped windows, popups and tooltips among them."""

    def __init__(self):
        x = ctypes.CDLL("libX11.so.6")
        x.XOpenDisplay.restype = ctypes.c_void_p
        x.XDefaultRootWindow.restype = ctypes.c_ulong
        x.XDefaultRootWindow.argtypes = [ctypes.c_void_p]
        x.XQueryTree.argtypes = [ctypes.c_void_p, ctypes.c_ulong] + [ctypes.c_void_p] * 4
        x.XGetWindowAttributes.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.c_void_p]
        x.XFree.argtypes = [ctypes.c_void_p]
        self.x, self.display = x, x.XOpenDisplay(None)
        self.root = x.XDefaultRootWindow(self.display)

    def mapped(self):
        root, parent = ctypes.c_ulong(), ctypes.c_ulong()
        children = ctypes.POINTER(ctypes.c_ulong)()
        count = ctypes.c_uint()
        self.x.XQueryTree(self.display, self.root, ctypes.byref(root), ctypes.byref(parent),
                          ctypes.byref(children), ctypes.byref(count))

        class Attributes(ctypes.Structure):
            _fields_ = [("x", ctypes.c_int), ("y", ctypes.c_int), ("width", ctypes.c_int),
                        ("height", ctypes.c_int), ("border", ctypes.c_int), ("depth", ctypes.c_int),
                        ("visual", ctypes.c_void_p), ("root", ctypes.c_ulong), ("class_", ctypes.c_int),
                        ("bit_gravity", ctypes.c_int), ("win_gravity", ctypes.c_int),
                        ("backing_store", ctypes.c_int), ("planes", ctypes.c_ulong), ("pixel", ctypes.c_ulong),
                        ("save_under", ctypes.c_int), ("colormap", ctypes.c_ulong),
                        ("installed", ctypes.c_int), ("map_state", ctypes.c_int), ("rest", ctypes.c_byte * 64)]

        found = set()
        for i in range(count.value):
            attributes = Attributes()
            if self.x.XGetWindowAttributes(self.display, children[i], ctypes.byref(attributes)):
                # IsViewable, and more than the helpers of one pixel.
                if attributes.map_state == 2 and attributes.width > 20 and attributes.height > 10:
                    found.add(children[i])
        if children:
            self.x.XFree(children)
        return found


class Pointer(threading.Thread):
    """Moves over the window's upper half, unless a step holds it."""

    def __init__(self, window):
        super().__init__(daemon=True)
        self.window, self.still = window, threading.Lock()

    def run(self):
        step = 0
        while app.poll() is None:
            with self.still:
                xdotool("mousemove", "--window", self.window, 120 + step % 7 * 150, 140 + step % 5 * 70)
            step += 1
            time.sleep(0.12)


def press(command, window=None):
    healthy()
    xdotool("windowfocus", "--sync", window or MAIN)
    xdotool("key", keys(command))


def key(name):
    healthy()
    xdotool("key", name)


def geometry(window):
    """Where a window lies on the display, and how wide it is."""
    said = dict(line.split("=") for line in xdotool("getwindowgeometry", "--shell", window).split())
    return int(said["X"]), int(said["Y"]), int(said["WIDTH"])


def done(what):
    healthy()
    print(f"ok  {what}  ({time.monotonic() - STARTED:.0f} s)", flush=True)


# The run.
until("window", status, 60)
MAIN = until("window of the app", lambda: xdotool("search", "--onlyvisible", "--name", "^SweeperSim$")).split()[0]
xdotool("windowmove", "--sync", MAIN, 0, 0)
phase("running", 60)
display = Display()
pointer = Pointer(MAIN)
pointer.start()

press("run_pause")
phase("paused")
clock_stands()
press("run_pause")
before = phase("running")[1]
until("advancing clock", lambda: clock() > before + 500, 20)
done("Space pauses and runs")

press("run_pause")
phase("paused")
before = clock_stands()
press("step")
until("one step", lambda: clock() > before, 10)
if clock_stands() - before > 100:
    fail("a step ran on")
done("Step advances a paused run")

press("run_pause")
until("two seconds of a run", lambda: clock() > 2000, 30)
before = clock()
press("reset")
until("a new run", lambda: 0 <= clock() < before, 30)
phase("running", 60)
done("Reset starts over")


tabs = {}


def selected(screen):
    """Whether the tab of a screen is the selected one; the panels below have tabs of their own."""
    if screen not in tabs:
        for node in shown():
            if node.get_role_name() == "page tab":
                # A tab is named by itself or by the label in it.
                tabs.update((text(n), node) for n in walk(node))
    return screen in tabs and tabs[screen].get_state_set().contains(Atspi.StateType.SELECTED)


for command, table_key in (("mcu_focus", "mcu_focus"), ("model", "model_3d"),
                           ("physics", "physics"), ("simulation", "simulation")):
    press(command)
    until(f"screen {word('screen', table_key)}", lambda: selected(word("screen", table_key)))
done("the four screens")


def percent():
    """The zoom figure of the screen in front."""
    global figure
    if figure is None:
        figure = find(matching=r"^\d+%$")
    return int(text(figure)[:-1]) if figure else 0


for screen, table_key in (("simulation", "simulation"), ("model", "model_3d")):
    press(screen)
    until(f"screen {screen}", lambda: selected(word("screen", table_key)))
    figure = None
    press("zoom_fit")
    fitted = until("zoom figure", percent)
    press("zoom_in")
    until(f"larger zoom on {screen}", lambda: percent() > fitted)
    larger = percent()
    press("zoom_out")
    until(f"smaller zoom on {screen}", lambda: 0 < percent() < larger)
    press("zoom_in")
    press("zoom_fit")
    until(f"fitted zoom on {screen}", lambda: percent() == fitted)
done("zoom in, out and fit")
press("simulation")

title = word("settings", "title")
press("session_settings")
until("session settings", lambda: find(title))
key("Escape")
until("session settings gone", lambda: not find(title))
done("session settings open and close")

# The menu, and an item of it by the arrow keys.
item = word("menu", "shortcuts")


press("main_menu")
until("main menu", lambda: find(item))
entries = [node for node in shown() if node.get_role_name() == "menu item"]


def focused():
    return next((text(n) for n in entries if n.get_state_set().contains(Atspi.StateType.FOCUSED)), None)


for _ in range(30):
    if focused() == item:
        break
    key("Down")
    time.sleep(0.15)
else:
    fail(f"the arrow keys do not reach {item} (at {focused()})")
key("Return")
until("shortcut list", lambda: find(word("cmd", "run_or_pause")))
key("Escape")
until("shortcut list gone", lambda: not find(word("cmd", "run_or_pause")))
press("shortcuts")
until("shortcut list by its key", lambda: find(word("cmd", "run_or_pause")))
key("Escape")
until("shortcut list gone", lambda: not find(word("cmd", "run_or_pause")))
done("menu and shortcut list")

# The column's heading is the robot and the run's phase.
heading = rf"·\s+{word('phase', 'running')}$"
until("robot column", lambda: find(matching=heading))
press("robot_column")
until("robot column gone", lambda: not find(matching=heading))
press("robot_column")
until("robot column back", lambda: find(matching=heading))
done("the robot column hides and shows")

# Its own window.
inspector = word("inspector", "title")


def inspector_window():
    return next((w for w in windows() if w.get_name() == inspector), None)


press("inspector")
opened = until("inspector window", inspector_window)
ids = until("inspector window on the display",
            lambda: xdotool("search", "--onlyvisible", "--name", f"^{inspector}$")).split()
# Without a window manager both windows lie at the corner: move it aside.
xdotool("windowmove", "--sync", ids[0], 700, 100)
xdotool("windowraise", ids[0])
until("close button", lambda: next(
    (n for n in walk(opened) if n.get_role_name() in ("button", "push button") and text(n) == "Close"), None))
# The places GTK tells leave out the paddings around a widget, enough to miss a
# round button: click where libadwaita draws it, in the header's far corner.
left, top, width = geometry(ids[0])
with pointer.still:
    xdotool("mousemove", left + width - 28, top + 28)
    xdotool("click", 1)
until("inspector window closed", lambda: not inspector_window())
done("inspector window opens and closes")

# The pointer at rest on each label of the robot's drawing tells it.
xdotool("windowraise", MAIN)
area = word("robot", "sensor_area")


def drawing():
    # Its name is the sensors and their readings once a run has reported.
    return find(matching=r"Cliff front-left") or find(area)


twin = until("the robot's drawing", drawing)
# Its place, a few pixels off (see above), serves to sweep over it.
box, (left, top, _) = Atspi.Component.get_extents(twin, Atspi.CoordType.WINDOW), geometry(MAIN)
# Rows of labels are 42 pixels high and start at the top; the last starts 62
# above the bottom. The first and last place lie well inside their rows.
rows = sorted({*range(24, box.height - 55, 42), box.height - 42})
told, missed = 0, []
with pointer.still:
    xdotool("mousemove", left + 5, top + 5)
    time.sleep(1)
    for side, x in (("left", 30), ("right", box.width - 30)):
        for y in rows:
            away = display.mapped()
            xdotool("mousemove", left + box.x + x, top + box.y + y)
            end = time.monotonic() + 1.5
            while time.monotonic() < end and not display.mapped() - away:
                time.sleep(0.05)
            healthy()
            if display.mapped() - away:
                told += 1
            else:
                missed.append(f"{side} {y}")
            # Rest there, as the app once ended while a pointer did.
            time.sleep(0.4)
            xdotool("mousemove", left + box.x + box.width // 2, top + box.y - 20)
            time.sleep(0.2)
# The columns are not equally full, so a place between two labels may be bare;
# the first and the last place of each column never are.
ends = {f"{side} {y}" for side in ("left", "right") for y in (rows[0], rows[-1])}
if ends & set(missed) or told < len(rows):
    fail(f"no tooltip at {missed} of the robot's drawing")
done(f"tooltips on the robot's drawing: {told} of {len(rows) * 2} places")

press("stop")
phase("stopped")
done("Stop ends the run")

press("quit")
try:
    app.wait(20)
except subprocess.TimeoutExpired:
    fail("Quit did not end the app")
if app.returncode != 0 or "panicked at" in printed():
    fail(f"the app ended with {app.returncode}")
print(f"PASS ui-check in {time.monotonic() - STARTED:.0f} s")
