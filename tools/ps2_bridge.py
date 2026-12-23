#!/usr/bin/env python3
"""PS2 pad (Linux joystick API) -> compact serial frames for an ESP32 Switch 2 emulator.

Usage:
  ps2_bridge.py --map [--dev /dev/input/js1]         guided mapping wizard, writes ps2_map.json
  ps2_bridge.py --probe [--dev ...]                  show raw events
  ps2_bridge.py --dry-run [--dev ...]                print decoded frames, no serial
  ps2_bridge.py --port /dev/ttyACM0 [--dev ...]      send frames to the ESP32
  ps2_bridge.py --selftest                           offline tests (frame, wizard, glitch filter)

Glitch filter: --noisy axis3,axis4,btn8,btn11 --debounce-ms 40
  Listed inputs only change after being stable for N ms; shorter blips are dropped.
  Other inputs keep zero added latency. --auto-noisy N listens N seconds with the pad
  untouched and fills the list for you.

Frame (10 bytes, little-endian):
  0xA5 | buttons u16 | dpad u8 | lx ly rx ry u8 (128 = centre; right/down = high) | player u8 | xor of bytes 0..8
Buttons bits (Switch layout): see SWITCH_BTN. Dpad bits: 1=up 2=down 4=left 8=right.
"""
import argparse, fcntl, json, os, select, struct, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
MAP_FILE = os.path.join(HERE, "ps2_map.json")

SWITCH_BTN = dict(Y=0, B=1, A=2, X=3, L=4, R=5, ZL=6, ZR=7,
                  MINUS=8, PLUS=9, LS=10, RS=11, HOME=12, CAPTURE=13)

# Defaults (guess). `--map` overwrites them via ps2_map.json.
BUTTON_MAP = {0: "X", 1: "A", 2: "B", 3: "Y", 4: "ZL", 5: "ZR",
              6: "L", 7: "R", 8: "MINUS", 9: "PLUS", 10: "LS", 11: "RS"}
# axis index -> (role, sign). sign -1 flips the axis. Roles: lx ly rx ry hatx haty
AXIS_MAP = {0: ("lx", 1), 1: ("ly", 1), 2: ("rx", 1), 3: ("ry", 1),
            4: ("hatx", 1), 5: ("haty", 1)}

JS_EVENT = struct.Struct("<IhBB")   # time ms, value, type, number
JS_BUTTON, JS_AXIS, JS_INIT = 1, 2, 0x80


def load_map(path=MAP_FILE):
    global BUTTON_MAP, AXIS_MAP
    if os.path.exists(path):
        d = json.load(open(path))
        BUTTON_MAP = {int(k): v for k, v in d["buttons"].items()}
        AXIS_MAP = {int(k): (v[0], v[1]) for k, v in d["axes"].items()}
        return True
    return False


def save_map(buttons, axes, path=MAP_FILE):
    json.dump({"buttons": {str(k): v for k, v in buttons.items()},
               "axes": {str(k): list(v) for k, v in axes.items()}}, open(path, "w"), indent=1)


class PadState:
    def __init__(self):
        self.buttons = 0
        self.axes = {"lx": 128, "ly": 128, "rx": 128, "ry": 128}
        self.dpad = 0

    def apply(self, etype, num, value):
        etype &= ~JS_INIT
        if etype == JS_BUTTON:
            name = BUTTON_MAP.get(num)
            if name:
                bit = 1 << SWITCH_BTN[name]
                self.buttons = (self.buttons | bit) if value else (self.buttons & ~bit)
        elif etype == JS_AXIS and num in AXIS_MAP:
            role, sign = AXIS_MAP[num]
            value = max(-32767, min(32767, value * sign))
            if role in self.axes:
                self.axes[role] = max(0, min(255, (value + 32768) >> 8))
            elif role == "hatx":
                self.dpad = (self.dpad & ~0b1100) | (4 if value < -8000 else 8 if value > 8000 else 0)
            elif role == "haty":
                self.dpad = (self.dpad & ~0b0011) | (1 if value < -8000 else 2 if value > 8000 else 0)

    def frame(self, player=0):
        a = self.axes
        body = struct.pack("<BHBBBBBB", 0xA5, self.buttons, self.dpad,
                           a["lx"], a["ly"], a["rx"], a["ry"], player)
        x = 0
        for b in body:
            x ^= b
        return body + bytes([x])


def decode(frame):
    if len(frame) != 10 or frame[0] != 0xA5:
        raise ValueError("bad frame")
    x = 0
    for b in frame[:9]:
        x ^= b
    if x != frame[9]:
        raise ValueError("bad checksum")
    _, btn, dpad, lx, ly, rx, ry, player, _ = struct.unpack("<BHBBBBBBB", frame)
    names = [n for n, i in SWITCH_BTN.items() if btn >> i & 1]
    return dict(buttons=names, dpad=dpad, lx=lx, ly=ly, rx=rx, ry=ry, player=player)


# ---------------------------------------------------------------- glitch filter
def key_of(etype, num):
    return ("btn" if (etype & ~JS_INIT) == JS_BUTTON else "axis") + str(num)


class Debouncer:
    """Hold changes on noisy inputs until stable for `ms`; others pass straight through."""
    def __init__(self, noisy, ms):
        self.noisy, self.ms = set(noisy), ms / 1000.0
        self.committed, self.pending = {}, {}

    def feed(self, etype, num, value, now):
        """Return list of (etype, num, value) to apply right now."""
        k = key_of(etype, num)
        if etype & JS_INIT or k not in self.noisy:
            self.committed[k] = value
            return [(etype, num, value)]
        if value == self.committed.get(k, 0):
            self.pending.pop(k, None)           # went back before settling: blip dropped
        elif k not in self.pending or self.pending[k][2] != value:
            self.pending[k] = (etype, num, value, now)
        return []

    def due(self, now):
        out = []
        for k, (e, n, v, t) in list(self.pending.items()):
            if now - t >= self.ms:
                self.committed[k] = v
                del self.pending[k]
                out.append((e, n, v))
        return out


def parse_noisy(s):
    return [x.strip() for x in s.split(",") if x.strip()]


# ---------------------------------------------------------------- I/O helpers
def open_js(dev):
    fd = os.open(dev, os.O_RDONLY | os.O_NONBLOCK)
    axes = fcntl.ioctl(fd, 0x80016A11, b"\0")[0]
    btns = fcntl.ioctl(fd, 0x80016A12, b"\0")[0]
    print(f"{dev}: {axes} axes, {btns} buttons", file=sys.stderr)
    return fd


def js_events(fd, timeout):
    """Yield (etype, num, value) events available within `timeout` seconds."""
    if select.select([fd], [], [], timeout)[0]:
        try:
            data = os.read(fd, JS_EVENT.size * 64)
        except BlockingIOError:
            return
        for off in range(0, len(data) - JS_EVENT.size + 1, JS_EVENT.size):
            _, value, etype, num = JS_EVENT.unpack_from(data, off)
            yield etype, num, value


def auto_noisy(fd, seconds):
    seen = set()
    t0 = time.time()
    while time.time() - t0 < seconds:
        for e, n, v in js_events(fd, 0.1):
            if not e & JS_INIT:
                seen.add(key_of(e, n))
    return sorted(seen)


# ---------------------------------------------------------------- wizard
BUTTON_STEPS = [("CROSS (X)", "B"), ("CIRCLE", "A"), ("SQUARE", "Y"), ("TRIANGLE", "X"),
                ("L1", "L"), ("R1", "R"), ("L2", "ZL"), ("R2", "ZR"),
                ("SELECT", "MINUS"), ("START", "PLUS"), ("L3 (click left stick)", "LS"),
                ("R3 (click right stick)", "RS")]
AXIS_STEPS = [("push the LEFT stick to the RIGHT and hold", "lx"),
              ("push the LEFT stick DOWN and hold", "ly"),
              ("push the RIGHT stick to the RIGHT and hold", "rx"),
              ("push the RIGHT stick DOWN and hold", "ry"),
              ("press D-PAD RIGHT and hold", "hatx"),
              ("press D-PAD DOWN and hold", "haty")]


def run_wizard(next_event, now, say=print, hold=0.15):
    """next_event(timeout)->(etype,num,value)|None ; now()->seconds. Returns (buttons, axes).
    An input only counts if held >= `hold` s, so short glitch bursts are ignored."""
    buttons, axes, used = {}, {}, set()

    def step(prompt, kind):
        say(f"  -> {prompt}")
        down = {}
        while True:
            ev = next_event(0.05)
            if ev:
                e, n, v = ev
                if not e & JS_INIT and (e == kind):
                    k = (e, n)
                    active = v != 0 if kind == JS_BUTTON else abs(v) > 16000
                    if active and (kind, n) not in used:
                        down.setdefault(k, (now(), v))
                    else:
                        down.pop(k, None)
            for k, (t, v) in down.items():
                if now() - t >= hold:
                    return k[1], v

    def release_all(kind, num):
        end = now() + 5
        while now() < end:
            ev = next_event(0.05)
            if ev and ev[0] == kind and ev[1] == num and (ev[2] == 0 if kind == JS_BUTTON else abs(ev[2]) < 16000):
                return

    say("Press and HOLD each input briefly when asked, then release. Don't touch anything else.")
    for label, sw in BUTTON_STEPS:
        num, _ = step(f"press {label}", JS_BUTTON)
        buttons[num] = sw
        used.add((JS_BUTTON, num))
        release_all(JS_BUTTON, num)
    for label, role in AXIS_STEPS:
        num, val = step(label, JS_AXIS)
        axes[num] = (role, 1 if val > 0 else -1)
        used.add((JS_AXIS, num))
        release_all(JS_AXIS, num)
    return buttons, axes


# ---------------------------------------------------------------- main loop
def run(dev, sink, player, hz=60, probe=False, duration=None, noisy=(), debounce_ms=40):
    fd = open_js(dev)
    deb = Debouncer(noisy, debounce_ms) if noisy else None
    st, last, nxt, t0 = PadState(), None, 0.0, time.time()
    try:
        while duration is None or time.time() - t0 < duration:
            now = time.time()
            for etype, num, value in js_events(fd, 1 / hz):
                if probe and not etype & JS_INIT:
                    print(f"{'button' if etype == JS_BUTTON else 'axis'} {num} = {value}")
                for ev in (deb.feed(etype, num, value, now) if deb else [(etype, num, value)]):
                    st.apply(*ev)
            if deb:
                for ev in deb.due(time.time()):
                    st.apply(*ev)
            now = time.time()
            if not probe and now >= nxt:
                f = st.frame(player)
                if f != last or now - nxt > 0.25:
                    sink(f)
                    last = f
                nxt = now + 1 / hz
    except KeyboardInterrupt:
        pass
    finally:
        os.close(fd)


# ---------------------------------------------------------------- selftest
def selftest():
    import tty, serial
    # 1. frame round trip over a raw pty
    master, slave = os.openpty()
    tty.setraw(slave)
    ser = serial.Serial(os.ttyname(slave), 115200, timeout=1)
    st = PadState()
    for e, n, v in [(JS_BUTTON, 2, 1), (JS_BUTTON, 9, 1), (JS_AXIS, 0, -32768),
                    (JS_AXIS, 1, 32767), (JS_AXIS, 4, 32767), (JS_AXIS, 5, -32767)]:
        st.apply(e, n, v)
    ser.write(st.frame(player=1))
    got = os.read(master, 10)
    d = decode(got)
    assert d["buttons"] == ["B", "PLUS"] and (d["lx"], d["ly"]) == (0, 255), d
    assert d["dpad"] == 9 and d["player"] == 1, d
    try:
        decode(got[:-1] + bytes([got[-1] ^ 1]))
        raise AssertionError("corrupt frame accepted")
    except ValueError:
        pass
    print("frame round trip OK:", d)

    # 2. glitch filter: 20 ms blip on noisy inputs dropped, real 100 ms press kept, quiet inputs instant
    deb = Debouncer(["axis4", "btn8"], 40)
    applied = []
    def feed(e, n, v, t):
        applied.extend(deb.feed(e, n, v, t)); applied.extend(deb.due(t))
    feed(JS_AXIS, 4, -32767, 0.000); feed(JS_BUTTON, 8, 1, 0.000)
    feed(JS_AXIS, 4, 0, 0.020); feed(JS_BUTTON, 8, 0, 0.020)
    feed(JS_BUTTON, 8, 0, 0.100)
    assert applied == [], applied                       # blip fully dropped
    feed(JS_BUTTON, 8, 1, 1.000); feed(JS_BUTTON, 8, 1, 1.020)
    assert applied == [], applied                       # not stable long enough yet
    applied.extend(deb.due(1.045))
    assert applied == [(JS_BUTTON, 8, 1)], applied      # committed after 40 ms
    applied.clear()
    feed(JS_BUTTON, 0, 1, 2.0)
    assert applied == [(JS_BUTTON, 0, 1)], applied      # non-noisy: immediate
    print("glitch filter OK")

    # 3. wizard with scripted events incl. a 20 ms noise burst that must be ignored
    clock = [0.0]
    script = []
    def at(dt, ev): script.append((dt, ev))
    names = {}                                            # raw number we will "press" per step
    order_buttons = [3, 1, 0, 2, 7, 6, 5, 4, 9, 8, 11, 10]  # arbitrary raw numbers
    order_axes = [(1, 1), (0, 1), (3, -1), (2, 1), (5, 1), (4, 1)]  # (raw axis, sign)
    for i, b in enumerate(order_buttons):
        if i == 0:                                        # glitch before first real press
            at(0.02, (JS_BUTTON, 8, 1)); at(0.02, (JS_BUTTON, 8, 0))
        at(0.05, (JS_BUTTON, b, 1)); at(0.30, None); at(0.05, (JS_BUTTON, b, 0))
    for a, sg in order_axes:
        at(0.05, (JS_AXIS, a, 32767 * sg)); at(0.30, None); at(0.05, (JS_AXIS, a, 0))
    it = iter(script)
    def next_event(timeout):
        try:
            dt, ev = next(it)
        except StopIteration:
            raise AssertionError("wizard asked for more input than scripted")
        clock[0] += dt
        return ev
    b, a = run_wizard(next_event, lambda: clock[0], say=lambda *_: None)
    expect_names = [s for _, s in BUTTON_STEPS]
    assert [b[n] for n in order_buttons] == expect_names, b
    assert a[3] == ("rx", -1) and a[1] == ("lx", 1) and a[5] == ("hatx", 1), a
    save_map(b, a, path=os.path.join(os.path.dirname(os.path.abspath(__file__)), ".selftest_map.json"))
    os.remove(os.path.join(HERE, ".selftest_map.json"))
    print("wizard OK (glitch ignored, inverted axis detected)")
    print("selftest OK")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--dev", default="/dev/input/js1")
    ap.add_argument("--port")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--player", type=int, default=0)
    ap.add_argument("--probe", action="store_true")
    ap.add_argument("--map", action="store_true", help="guided mapping wizard")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--seconds", type=float)
    ap.add_argument("--noisy", default="", help="e.g. axis3,axis4,btn8,btn11")
    ap.add_argument("--debounce-ms", type=int, default=40)
    ap.add_argument("--auto-noisy", type=float, metavar="SECONDS",
                    help="leave the pad untouched for N s; inputs that fire become --noisy")
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    if a.map:
        fd = open_js(a.dev)
        def next_event(timeout):
            for ev in js_events(fd, timeout):
                if not ev[0] & JS_INIT:
                    return ev
            return None
        b, ax = run_wizard(next_event, time.time)
        save_map(b, ax)
        print(f"Saved {MAP_FILE}")
        return
    loaded = load_map()
    print("mapping:", "ps2_map.json" if loaded else "built-in default (unverified)", file=sys.stderr)
    noisy = parse_noisy(a.noisy)
    if a.auto_noisy:
        print(f"Don't touch the pad for {a.auto_noisy:.0f} s ...", file=sys.stderr)
        fd = open_js(a.dev)
        noisy = sorted(set(noisy) | set(auto_noisy(fd, a.auto_noisy)))
        os.close(fd)
        print("noisy inputs:", ",".join(noisy) or "(none)", file=sys.stderr)
    if a.probe:
        return run(a.dev, None, a.player, probe=True, duration=a.seconds)
    if a.dry_run or not a.port:
        sink = lambda f: print(decode(f))
    else:
        import serial
        sink = serial.Serial(a.port, a.baud).write
    run(a.dev, sink, a.player, duration=a.seconds, noisy=noisy, debounce_ms=a.debounce_ms)


if __name__ == "__main__":
    main()
