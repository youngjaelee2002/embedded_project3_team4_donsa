"""돈사 지킴이 viewer (v3 + v4): camera + all three boards + task priorities in one window.

    pip install pyserial pygame-ce
    python donsa_viewer.py COM4            (115200, v3 firmware, run.cmd)
    python donsa_viewer.py COM3 4000000    (v4.3 firmware with the DDR, run_ddr.cmd; v4.1/4.2: 2000000)
    python donsa_viewer.py --selftest      (parser test, no board)

v4.1: the board sends camera frames as 'Y' chunks: 38,400 B = the 153,600 FIFO bytes (320x240
YUV422 with dropped bytes) averaged in groups of 4 on the board (v4.0 sent all 153,600 B at 921600 Bd).
This viewer builds a 320x240 grey image from them (line length from the board's status, CAM_SPLIT as
in vision.c, line starts re-found line by line). Keys: [ ] = left/right split of a line (start 0.33),
S = save PNG + .bin (4-byte means), H = camera frames on/off (board).
v4.2/4.3 keys (board, no rebuild): J = camera pause 30/60/100 ms, K = FIFO read clock 10/5/2.5 MHz,
U = console 4 <-> 2 Mbaud (viewer follows), Q = sensor image-quality preset on/off (Linux ov7670
defaults: gamma, AEC/AGC, de-noise), X = sensor colour-bar test pattern, E = brightness -2..+2.

Keys in the window: B = relearn empty floor, T = board text mode (viewer stops; press T in
PuTTY to come back), Z = next zone layout (2x3 3x3 3x4 4x4 4x6), L = zone calibration
(any loud sound, not only coughs), C = clear the zone test table, Esc = quit.
Zone test: click the zone where you make the sound, then cough/clap there several times.
Every classified window is logged to zone_test.csv with the clicked (true) zone. Thresholds for OK / WARN / FAIL are at the top: change them
here, the board does not need a rebuild.
"""
import struct
import sys
import threading
import time
from collections import deque

try:                                    # 2026-12-15: sensor signboard (Tab = old text list)
    import signboard
except ImportError:
    signboard = None

# ---------------------------------------------------------------- judgement thresholds
LINK_TIMEOUT_MS = 2000      # Nucleo / Uno heartbeat age
REMOTE_TTL_MS = 3000        # Nucleo SAFETY state age (Zybo keeps it 3 s)
MOTOR_HOT_C = 45.0          # Nucleo HOT_ON_DECI
CAM_MIN_FPS = 3.0           # video frames processed per second
STACK_MIN_WORDS = 40        # task stack high-water mark
CNN_MAX_MS = 900            # one CNN window must finish within the next window

GRID_W, GRID_H, BOX_X_CM, BOX_Y_CM = 80, 60, 40.0, 60.0
RAW_BYTES = 38400           # v4.1: zybo/app/config.h CAM_SNAP_BYTES (CAM_FULL_BYTES / 4)
RAW_UNIT = 4                # FIFO bytes per received byte (board averages 4)
HI_W, HI_H = 320, 240       # v4: grey image built from a raw frame
# v5 (run_v5.cmd passes "v5"): camera without FIFO. The board sends the Y image itself as 2-pixel
# means (160 x 240 = RAW_BYTES), not FIFO bytes: no line search, no averaging, just widen to 320.
V5_DIRECT = "v5" in sys.argv[3:]
CAM_SPLIT = 0.33            # zybo/app/config.h CAM_SPLIT_X100 / 100 (left half of a line in bytes)
HI_METHODS = ["board avg4"]  # v4.1: the board sends 4-byte means (v4.0 offered avg4/avg2/raw here)
HI_SHOW_S = 10.0            # show the grey image while it is younger than this
MATCH_FROM = 0.45           # line re-sync compares bytes from here to the end of the line (fewer drops)
MICS = {"M1": (4.5, 4.0), "M2": (4.5, 56.5), "M3": (37.5, 30.0)}   # zybo/app/config.h, cm
ZONE_SHOW_MS = 4000         # keep the last zone highlighted this long
ZONE_REASONS = ["", "LOW_PEAK", "NO_COMMON", "WEAK", "CLOSE"]
SYS_FAN_ON, SYS_CAM_OK, SYS_POWER_OK, SYS_LINK_N, SYS_LINK_U = 0x10, 0x20, 0x40, 0x80, 0x100
ALERT_NAMES = ["FIRE", "SUSPECT", "FAN FAIL", "NO VENT", "WATER", "IMMOBILE", "COUGH x2", "POWER"]
REMOTE_NAMES = {1: "flame", 2: "hot", 16: "local-stop", 32: "fan-on"}
TASK_STATES = ["run", "ready", "blocked", "suspend", "deleted"]


# ---------------------------------------------------------------- protocol
class Parser:
    """0xA5 0x5A | type | len16 LE | payload | sum8(type..payload). Other bytes = text."""

    def __init__(self):
        self.buf = bytearray()
        self.text = bytearray()

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            k = self.buf.find(b"\xa5\x5a")
            if k < 0:
                keep = 1 if self.buf.endswith(b"\xa5") else 0
                self._text(self.buf[:len(self.buf) - keep], out)
                del self.buf[:len(self.buf) - keep]
                return out
            if k:
                self._text(self.buf[:k], out)
                del self.buf[:k]
            if len(self.buf) < 5:
                return out
            kind, length = self.buf[2], self.buf[3] | self.buf[4] << 8
            if length > 6000:                       # not a frame: drop the marker
                del self.buf[:2]
                continue
            if len(self.buf) < 6 + length:
                return out
            payload = bytes(self.buf[5:5 + length])
            if (kind + (length & 0xff) + (length >> 8) + sum(payload)) & 0xff == self.buf[5 + length]:
                out.append((chr(kind), payload))
                del self.buf[:6 + length]
            else:
                del self.buf[:2]

    def _text(self, data, out):
        self.text += data
        while b"\n" in self.text:
            line, _, rest = self.text.partition(b"\n")
            self.text = bytearray(rest)
            s = line.decode("utf-8", "replace").strip()
            if s:
                out.append(("T", s))


def parse_status(p):
    r = Reader(p)
    s = {}
    s["ver"] = r.u8()
    s["uptime"] = r.u32()
    s["alerts"] = r.u8()
    s["sys"] = r.u16()
    s["age_n"], s["age_u"] = r.u16(), r.u16()
    s["remote"], s["remote_age"], s["local"] = r.u8(), r.u16(), r.u8()
    s["mq5"], s["mq5_valid"], s["gas"] = r.u16(), r.u8(), r.u8()
    s["motor"], s["air"], s["hum"] = r.i16() / 10, r.i16() / 10, r.i16() / 10
    s["water_low"], s["power_lost"], s["ack"] = r.u8(), r.u8(), r.u8()
    s["smoke"], s["smoke_level"], s["line"], s["motion"] = r.u8(), r.u8(), r.u16() / 100, r.u16()
    count = r.u8()
    pigs = [(r.u8(), r.u8(), r.u8() / 4, r.u8() / 4) for _ in range(5)]
    s["pigs"] = pigs[:count]
    s["frames"], s["dropped"], s["audio_lost"], s["peak"] = r.u32(), r.u32(), r.u32(), r.i32()
    s["cnn_runs"], s["cnn_ms"], s["cnn_p"] = r.u32(), r.u16(), r.u8()
    s["cough_age"], s["cough_p"], s["cough_located"] = r.u16(), r.u8(), r.u8()
    s["cough_x"], s["cough_y"] = r.u8() / 4, r.u8() / 4
    if s["ver"] < 3:
        raise ValueError("board firmware is older than this viewer (status v%d, need v3)" % s["ver"])
    s["cols"], s["rows"], s["calibrate"], s["mic"] = r.u8(), r.u8(), r.u8(), r.u8()
    s["zone_age"], s["zone_cough"] = r.u16(), r.u8()
    s["zone"], s["zone2"], s["zone_reason"], s["zone_used"] = r.u8(), r.u8(), r.u8(), r.u8()
    s["zone_score"], s["zone_next"] = r.i16(), r.i16()
    s["zone_x"], s["zone_y"], s["win_peak"] = r.u8() / 4, r.u8() / 4, r.u32()
    s["heap"], s["heap_min"], s["isr_err"] = r.u32(), r.u32(), r.u32()
    tasks = []
    for _ in range(r.u8()):
        name = r.raw(8).split(b"\0")[0].decode("ascii", "replace")
        tasks.append(dict(name=name, base=r.u8(), cur=r.u8(), cpu=r.u8() / 2, state=r.u8(), stack=r.u16()))
    s["tasks"] = tasks
    # 2026-12-15: water level (Uno A1 ADC code) after the task table; missing in older firmware
    try:
        w = r.u16()
        s["water_raw"] = None if w == 0xFFFF else w
    except ValueError:
        s["water_raw"] = None
    return s


class Reader:
    def __init__(self, data):
        self.d, self.i = data, 0

    def raw(self, n):
        v = self.d[self.i:self.i + n]
        self.i += n
        if len(v) < n:
            raise ValueError("short status frame")
        return v

    def u8(self): return self.raw(1)[0]
    def u16(self): return struct.unpack("<H", self.raw(2))[0]
    def i16(self): return struct.unpack("<h", self.raw(2))[0]
    def u32(self): return struct.unpack("<I", self.raw(4))[0]
    def i32(self): return struct.unpack("<i", self.raw(4))[0]


# ---------------------------------------------------------------- judgement
OK, WARN, FAIL, INFO = "OK", "WARN", "FAIL", "INFO"


def judge(s, fps):
    rows = []   # (section, item, level, text)
    sysb = s["sys"]
    # Nucleo
    a = s["age_n"]
    rows.append(("Nucleo", "link", OK if a < LINK_TIMEOUT_MS else FAIL,
                 "%d ms" % a if a < 65535 else "never heard"))
    fresh = s["remote_age"] < REMOTE_TTL_MS
    flags = [n for b, n in REMOTE_NAMES.items() if s["remote"] & b]
    rows.append(("Nucleo", "safety", (WARN if s["remote"] & 3 else OK) if fresh else FAIL,
                 (", ".join(flags) or "clear") if fresh else "no SAFETY report"))
    m = s["motor"]
    rows.append(("Nucleo", "motor", FAIL if m <= -100 else WARN if m >= MOTOR_HOT_C else OK,
                 "no DS18B20" if m <= -100 else "%.1f C" % m))
    rows.append(("Nucleo", "air", WARN if s["air"] <= -100 else OK,
                 "no DHT11" if s["air"] <= -100 else "%.1f C  %.0f %%" % (s["air"], s["hum"])))
    rows.append(("Nucleo", "fan", INFO, "ON" if sysb & SYS_FAN_ON else "OFF"))
    # Uno
    a = s["age_u"]
    rows.append(("Uno", "link", OK if a < LINK_TIMEOUT_MS else FAIL, "%d ms" % a if a < 65535 else "never heard"))
    rows.append(("Uno", "MQ-5", FAIL if not s["mq5_valid"] else WARN if s["gas"] else OK,
                 ("%d  gas!" if s["gas"] else "%d") % s["mq5"] if s["mq5_valid"] else "no sample (1.5 s)"))
    rows.append(("Uno", "power", FAIL if s["power_lost"] else OK, "LOST" if s["power_lost"] else "ok"))
    rows.append(("Uno", "water", WARN if s["water_low"] else OK, "LOW" if s["water_low"] else "ok"))
    # Zybo
    rows.append(("Zybo", "DDR", OK if sysb & 0x400 else INFO,
                 "on (16-bit, v4): raw camera frames" if sysb & 0x400 else "off (OCM only, v3)"))
    if not sysb & 0x200:
        rows.append(("Zybo", "camera", INFO, "off  (V = on, test only: froze the board once)"))
    else:
      rows.append(("Zybo", "camera", FAIL if not sysb & SYS_CAM_OK else WARN if fps < CAM_MIN_FPS else OK,
                 "no SCCB answer" if not sysb & SYS_CAM_OK else
                 "%.1f fps  line %.1f  pigs %d  drop %d" % (fps, s["line"], len(s["pigs"]), s["dropped"])))
    rows.append(("Zybo", "smoke", WARN if s["smoke"] else OK, "level %d%s" % (s["smoke_level"], "  SMOKE" if s["smoke"] else "")))
    rows.append(("Zybo", "audio", WARN if s["audio_lost"] else OK, "peak %d  dma lost %d" % (s["peak"], s["audio_lost"])))
    rows.append(("Zybo", "CNN", WARN if s["cnn_ms"] > CNN_MAX_MS else OK,
                 "%d ms  p=%.2f  runs %d" % (s["cnn_ms"], s["cnn_p"] / 100, s["cnn_runs"])))
    if s["cough_age"] < 65535:
        where = "zone %d" % s["cough_located"] if s["cough_located"] else "zone unknown"
        rows.append(("Zybo", "last cough", INFO, "%.0f s ago  p=%.2f  %s" % (s["cough_age"] / 1000, s["cough_p"] / 100, where)))
    rows.append(("Zybo", "zone mode", INFO, "%dx%d  %s  CNN mic M%d  peak %d" % (
        s["cols"], s["rows"], "CALIBRATION (any sound)" if s["calibrate"] else "cough only", s["mic"] + 1, s["win_peak"])))
    if s["zone_age"] < 65535:
        ok = s["zone_reason"] == 0 and s["zone"]
        what = "zone %d" % s["zone"] if ok else "UNKNOWN %s" % ZONE_REASONS[min(s["zone_reason"], 4)]
        rows.append(("Zybo", "last zone", OK if ok else WARN, "%s  (top %d / 2nd %d  score %d/%d  %s)  %.0f s ago" % (
            what, s["zone"], s["zone2"], s["zone_score"], s["zone_next"], "cough" if s["zone_cough"] else "sound",
            s["zone_age"] / 1000)))
    else:
        rows.append(("Zybo", "last zone", INFO, "none yet"))
    rows.append(("Zybo", "heap", WARN if s["heap_min"] < 1024 else OK, "%d free (min %d)" % (s["heap"], s["heap_min"])))
    return rows


# ---------------------------------------------------------------- v4 raw camera frames
class RawFrame:
    """Collects 'Y' chunks (3-byte offset LE + data) into one RAW_BYTES frame."""

    def __init__(self):
        self.buf = bytearray(RAW_BYTES)
        self.got = 0

    def add(self, payload):
        """returns the complete frame (bytes) when its last chunk arrives, else None"""
        if len(payload) < 4:
            return None
        off = payload[0] | payload[1] << 8 | payload[2] << 16
        data = payload[3:]
        if off == 0:
            self.got = 0
        if off + len(data) > RAW_BYTES:
            return None
        self.buf[off:off + len(data)] = data
        self.got += len(data)
        if off + len(data) == RAW_BYTES:
            done, self.got = self.got == RAW_BYTES, 0
            return bytes(self.buf) if done else None
        return None


def line_starts(raw, line_bytes, lines, search=24, unit=1):
    """Start of every camera line in the frame. Dropped bytes make the lines a little shorter
    or longer at random, and over 240 lines the error adds up, so each start is searched around
    the predicted one: the offset whose 4-byte means match the line above best (sum of absolute
    differences, small penalty for moving away from the prediction).
    unit = FIFO bytes per sample of raw (1: raw bytes, 4: the board's 4-byte means; then
    line_bytes and search are in samples)."""
    n = len(raw)
    if unit == 1:
        a4 = [raw[i] + raw[i + 1] + raw[i + 2] + raw[i + 3] for i in range(n - 3)]   # phase-free signal
        step = 4
    else:
        a4, step = raw, 1                                     # already means
    a0, a1 = int(line_bytes * MATCH_FROM), int(line_bytes * 0.97)   # compared part of a line
    starts = [0.0]
    for _ in range(1, lines):
        prev = int(starts[-1])
        pred = starts[-1] + line_bytes
        ref = a4[prev + a0:prev + a1:step]
        best, best_d = None, 0
        for d in range(-search, search + 1):
            st = int(pred) + d
            if st < 0 or st + a1 >= len(a4):
                continue
            cand = a4[st + a0:st + a1:step]
            cost = sum(abs(x - y) for x, y in zip(ref, cand)) + abs(d) * len(ref) // 4
            if best is None or cost < best:
                best, best_d = cost, d
        starts.append(pred + best_d if best is not None else pred)
    return starts


def estimate_line(raw, unit=RAW_UNIT, lo=400, hi=700):
    """Camera line length in FIFO bytes, measured on the frame itself: the shift (in samples of
    raw) at which the frame matches itself best (mean absolute difference), coarse then fine.
    Board frames 2026-12-14 (hand in front of the camera): ~146.3 samples = ~585 B, while the
    board's own estimate (status 'line') was 0.0 and the default 640 drew slanted stripes."""
    n = len(raw)

    def cost(L, step):
        s = c = 0
        for i in range(0, n - int(L) - 2, step):
            j = i + L
            a = int(j)
            f = j - a
            s += abs(raw[i] - (raw[a] * (1 - f) + raw[a + 1] * f))
            c += 1
        return s / max(c, 1)

    best = min(range(lo // unit, hi // unit + 1), key=lambda L: cost(L, 13))
    fine = min((best + d / 10 for d in range(-10, 11)), key=lambda L: cost(L, 5))
    return fine * unit


def despike_row(row, half=4, limit=8):
    """samples more than limit away from the median of their 9 neighbours along the line are
    replaced by that median: removes the clusters of wrong samples the 3x3 median leaves"""
    n = len(row)
    out = row[:]
    for x in range(n):
        m = sorted(row[max(0, x - half):x + half + 1])
        m = m[len(m) // 2]
        if abs(row[x] - m) > limit:
            out[x] = m
    return out


def median3x3(grid):
    """3x3 median of a list of equal-length rows (edges keep their value)"""
    h, w = len(grid), len(grid[0]) if grid else 0
    out = [row[:] for row in grid]
    for y in range(1, h - 1):
        a, b, c = grid[y - 1], grid[y], grid[y + 1]
        o = out[y]
        for x in range(1, w - 1):
            o[x] = sorted((a[x - 1], a[x], a[x + 1], b[x - 1], b[x], b[x + 1], c[x - 1], c[x], c[x + 1]))[4]
    return out


def build_grey(raw, line_bytes, method="avg2", split=None, resync=True, unit=RAW_UNIT, denoise=True):
    """320x240 grey image (bytes) from a raw FIFO frame.
    The FIFO module drops bytes, so a camera line is line_bytes long (from the board's estimate,
    status 'line' x 8) instead of 640 and its left half is compressed (split = share of a line's
    bytes in the left half of the picture, CAM_SPLIT as in vision.c). Line starts are re-found
    line by line (line_starts). avg2/avg4 average 2/4 neighbouring bytes, so the U,Y,V,Y order
    does not matter (phase independent). unit 4 (v4.1): raw holds 4-byte means from the board,
    each sample is used as it is."""
    n = len(raw)
    split = CAM_SPLIT if split is None else split
    if not line_bytes or line_bytes < 200:
        line_bytes = 640.0
    win = max(1, {"avg2": 2, "avg4": 4}.get(method, 1) // unit) if unit == 1 else 1
    line_bytes = line_bytes / unit                            # in samples of raw
    lines = max(1, min(HI_H, int((n - win - 1) / line_bytes)))
    starts = (line_starts(raw, line_bytes, lines, max(6, 24 // unit), unit) if resync
              else [l * line_bytes for l in range(lines)])
    xs = []
    for x in range(HI_W):
        u = (x + 0.5) / HI_W
        xs.append((u * 2 * split if u < 0.5 else split + (u - 0.5) * 2 * (1 - split)) * line_bytes)
    out = bytearray(HI_W * HI_H)
    if unit != 1 and denoise:
        # v4.1: the board frames have sparse wrong samples (single 4-byte means 20-25 too high or
        # far too low, along brightness contours, frames 2026-12-14). Lay the samples out as a
        # line x sample grid and take a 3x3 median twice (about a 5x5 median, ~0.2 s).
        cols = int(line_bytes)
        grid = []
        for l in range(lines):
            b = int(starts[l])
            r = raw[b:b + cols]
            grid.append(list(r) + [r[-1] if r else 0] * (cols - len(r)))
        grid = [despike_row(r) for r in grid]
        for _ in range(2):
            grid = median3x3(grid)
        for y in range(HI_H):
            g = grid[min(lines - 1, int(y * lines / HI_H))]
            row = y * HI_W
            for x in range(HI_W):
                out[row + x] = g[min(cols - 1, int(xs[x]))]
    else:
        for y in range(HI_H):
            base = starts[min(lines - 1, int(y * lines / HI_H))]
            row = y * HI_W
            for x in range(HI_W):
                i = int(base + xs[x])
                if i + win > n:
                    i = n - win
                out[row + x] = sum(raw[i:i + win]) // win
    srt = sorted(out)
    lo, hi = srt[len(out) // 100], srt[len(out) * 99 // 100]                      # 1 % / 99 % stretch
    span = max(hi - lo, 1)
    return bytes(min(255, max(0, (v - lo) * 255 // span)) for v in out)


# ---------------------------------------------------------------- self test
def selftest():
    p = bytearray([3]) + struct.pack("<IBH", 12345, 0x02, SYS_FAN_ON | SYS_CAM_OK | SYS_LINK_N)
    p += struct.pack("<HHBHB", 120, 65535, 0x21, 300, 0x04)
    p += struct.pack("<HBB", 512, 1, 1) + struct.pack("<hhh", 315, 280, 550)
    p += bytes([0, 0, 0, 0, 3]) + struct.pack("<HH", 5980, 17) + bytes([2])
    p += bytes([1, 0, 30, 50, 2, 1, 100, 120]) + bytes(12)
    p += struct.pack("<IIIi", 100, 3, 0, 23000) + struct.pack("<IHB", 40, 412, 12)
    p += struct.pack("<HBBBB", 2000, 81, 1, 48, 120) + struct.pack("<BBBBHBBBBBhhBBI", 2, 3, 1, 0, 500, 1, 4, 3, 0, 4, 312, 210, 120, 120, 40000)
    p += struct.pack("<III", 4000, 3000, 0)
    p += bytes([1]) + b"cnn\0\0\0\0\0" + bytes([4, 5, 61, 2]) + struct.pack("<H", 120)
    frame = lambda t, d: b"\xa5\x5a" + bytes([ord(t), len(d) & 255, len(d) >> 8]) + d + bytes(
        [(ord(t) + (len(d) & 255) + (len(d) >> 8) + sum(d)) & 255])
    stream = b"boot banner\r\n" + frame("S", bytes(p)) + frame("V", bytes(range(256)) * 18 + bytes(192)) + \
        frame("E", b"ALARM FIRE SUSPECT") + b"\xa5\x5a\x53\xff\xff junk"
    ps, got = Parser(), []
    for i in range(0, len(stream), 7):           # arbitrary chunking like a serial port
        got += ps.feed(stream[i:i + 7])
    kinds = [k for k, _ in got]
    assert kinds == ["T", "S", "V", "E"], kinds
    s = parse_status(got[1][1])
    assert s["zone"] == 4 and s["cols"] == 2 and s["zone_x"] == 30 and s["win_peak"] == 40000
    assert s["mq5"] == 512 and s["pigs"][1] == (2, 1, 25.0, 30.0) and s["tasks"][0]["cur"] == 5, s
    assert len(got[2][1]) == 4800
    for row in judge(s, 9.5):
        print("  %-7s %-10s %-5s %s" % row)
    # v4: raw frame chunks -> one frame -> 320x240 grey image
    raw = bytes((i * 7) & 255 for i in range(RAW_BYTES))
    ps2, rf, frames = Parser(), RawFrame(), []
    stream = b"".join(frame("Y", bytes([o & 255, (o >> 8) & 255, o >> 16]) + raw[o:o + 4096])
                      for o in range(0, RAW_BYTES, 4096))
    for i in range(0, len(stream), 1000):
        for k, d in ps2.feed(stream[i:i + 1000]):
            if k == "Y":
                f = rf.add(d)
                if f:
                    frames.append(f)
    assert len(frames) == 1 and frames[0] == raw
    for m in HI_METHODS + ["avg4"]:
        g = build_grey(frames[0], 476.0, m)
        assert len(g) == HI_W * HI_H, (m, len(g))
    L = estimate_line(bytes((((i % 146) * 255) // 146) for i in range(RAW_BYTES)))   # 146 samples = 584 B
    assert abs(L - 584) < 2, L
    g = build_grey(bytes(153600), 476.0, "avg4", unit=1)        # v4.0 raw frames still decode
    assert len(g) == HI_W * HI_H
    print("selftest OK:", kinds, "task", s["tasks"][0], "+ raw frame", len(frames[0]), "bytes")


# ---------------------------------------------------------------- window
class ZoneTest:
    """Accuracy of the current layout: each new zone result is scored against the clicked zone."""

    def __init__(self):
        self.truth, self.last_age, self.rows_seen = 0, None, {}
        self.f = open("zone_test.csv", "a", encoding="utf-8")

    def clear(self):
        self.rows_seen = {}

    def update(self, s):
        age = s["zone_age"]
        fresh = self.last_age is not None and age < self.last_age        # a new result arrived
        self.last_age = age
        if not fresh or age >= 65535 or not self.truth:
            return
        got = s["zone"] if s["zone_reason"] == 0 else 0
        r = self.rows_seen.setdefault(self.truth, [0, 0, 0])               # ok, unknown, wrong
        r[0 if got == self.truth else 1 if got == 0 else 2] += 1
        self.f.write("%s,%dx%d,%d,%d,%d,%s,%d,%d,%d\n" % (time.strftime("%H:%M:%S"), s["cols"], s["rows"], self.truth,
                     got, s["zone"], ZONE_REASONS[min(s["zone_reason"], 4)], s["zone_score"], s["zone_next"],
                     s["zone_cough"]))
        self.f.flush()

    def draw(self, text, x, y, colors):
        text("zone test (truth = clicked)", x, y, (200, 200, 255))
        y += 22
        text("zone   n   ok  unk  wrong", x, y, (150, 150, 160))
        tot = [0, 0, 0]
        for z in sorted(self.rows_seen):
            ok, unk, bad = self.rows_seen[z]
            n = ok + unk + bad
            tot = [tot[0] + ok, tot[1] + unk, tot[2] + bad]
            y += 19
            text("%4d %4d %4d %4d %5d" % (z, n, ok, unk, bad), x, y, colors[OK] if ok >= 0.9 * n else colors[WARN])
        n = sum(tot)
        if n:
            y += 22
            text("all: ok %d%%  unknown %d%%  wrong %d%%" % (100 * tot[0] // n, 100 * tot[1] // n, 100 * tot[2] // n),
                 x, y, colors[OK] if tot[0] >= 0.9 * n else colors[WARN])


def run(port, baud=115200):
    import pygame
    import serial

    ser = serial.serial_for_url(port, baud, timeout=0.05)
    parser = Parser()
    state = {"status": None, "image": None, "fps": 0.0,
             "raw": None, "raw_t": 0.0, "raw_dt": 0.0, "grey": None, "method": 0, "split": CAM_SPLIT}
    rawframe = RawFrame()
    line_hist = deque(maxlen=5)                                  # v4.1: measured line lengths
    events = deque(maxlen=12)
    history = deque(maxlen=6)
    lock = threading.Lock()
    memo = {}                                                    # signboard: last cough
    view = {"sign": signboard is not None}

    def reader():
        while True:
            data = ser.read(4096)
            if not data:
                continue
            for kind, payload in parser.feed(data):
                with lock:
                    if kind == "S":
                        try:
                            s = parse_status(payload)
                        except (ValueError, struct.error) as e:
                            events.appendleft(time.strftime("%H:%M:%S ") + "bad status frame: %s" % e)
                            continue
                        history.append((time.time(), s["frames"]))
                        if len(history) >= 2:
                            (t0, f0), (t1, f1) = history[0], history[-1]
                            state["fps"] = (f1 - f0) / max(t1 - t0, 1e-3)
                        state["status"] = s
                    elif kind == "V" and len(payload) == GRID_W * GRID_H:
                        state["image"] = payload
                    elif kind == "Y":                               # v4 raw camera chunk
                        f = rawframe.add(payload)
                        if f:
                            now = time.time()
                            state["raw_dt"] = now - state["raw_t"] if state["raw_t"] else 0.0
                            state["raw"], state["raw_t"] = f, now
                            state["grey"] = None                    # rebuilt by the window loop
                    elif kind in "ET":
                        line = payload if kind == "T" else payload.decode("utf-8", "replace")
                        events.appendleft(time.strftime("%H:%M:%S ") + line)
                        if signboard:
                            signboard.note_event(line, memo)

    threading.Thread(target=reader, daemon=True).start()
    pygame.init()
    screen = pygame.display.set_mode((1360, 780))
    pygame.display.set_caption("donsa viewer  (%s, %d Bd)" % (port, baud))
    font = pygame.font.SysFont("consolas,malgungothic,monospace", 16)
    big = pygame.font.SysFont("consolas,malgungothic,monospace", 22, bold=True)
    colors = {OK: (70, 200, 90), WARN: (240, 190, 40), FAIL: (235, 70, 60), INFO: (150, 170, 200)}
    scale, ox, oy = 7, 20, 60
    clock = pygame.time.Clock()

    def text(s, x, y, color=(220, 220, 220), f=None):
        # pygame-ce refuses NUL/control characters; a garbled event line used to crash the viewer
        s = "".join(c for c in str(s) if c.isprintable())
        screen.blit((f or font).render(s, True, color), (x, y))

    zt = ZoneTest()
    while True:
        for ev in pygame.event.get():
            if ev.type == pygame.QUIT or (ev.type == pygame.KEYDOWN and ev.key == pygame.K_ESCAPE):
                pygame.quit()
                return
            # key codes, not ev.unicode: with the Korean IME on, unicode is a Hangul letter
            keymap = {pygame.K_b: "b", pygame.K_t: "t", pygame.K_r: "r", pygame.K_z: "z", pygame.K_l: "l",
                      pygame.K_v: "v", pygame.K_p: "p", pygame.K_h: "h",
                      pygame.K_j: "j", pygame.K_k: "k", pygame.K_u: "u",                  # v4.2
                      pygame.K_q: "q", pygame.K_x: "x", pygame.K_e: "e",                  # v4.3
                      pygame.K_g: "g"}                                                    # v5: exposure lock
            if ev.type == pygame.KEYDOWN and ev.key in keymap:
                ser.write(keymap[ev.key].encode())
                events.appendleft(time.strftime("%H:%M:%S ") + "key '%s' sent to the Zybo" % keymap[ev.key])
                if ev.key == pygame.K_z:
                    zt.clear()
                if ev.key == pygame.K_u:                    # v4.2: board switches 2 <-> 4 Mbaud ~0.15 s later
                    time.sleep(0.3)
                    new = 4000000 if ser.baudrate != 4000000 else 2000000
                    try:
                        ser.baudrate = new
                        pygame.display.set_caption("donsa viewer  (%s, %d Bd)" % (port, new))
                        events.appendleft(time.strftime("%H:%M:%S ") + "port now %d Bd" % new)
                    except Exception as e:
                        events.appendleft(time.strftime("%H:%M:%S ") + "baud change failed: %s" % e)
            if ev.type == pygame.KEYDOWN and ev.key == pygame.K_c:
                zt.clear()
            if ev.type == pygame.KEYDOWN and ev.key == pygame.K_TAB and signboard:   # signboard <-> text list
                view["sign"] = not view["sign"]
            if ev.type == pygame.KEYDOWN and ev.key == pygame.K_f:          # v4: image method
                with lock:
                    state["method"] = (state["method"] + 1) % len(HI_METHODS)
                    state["grey"] = None
                events.appendleft(time.strftime("%H:%M:%S ") + "image method " + HI_METHODS[state["method"]])
            if ev.type == pygame.KEYDOWN and ev.key in (pygame.K_LEFTBRACKET, pygame.K_RIGHTBRACKET):
                with lock:                                                  # v4: line split
                    d = -0.02 if ev.key == pygame.K_LEFTBRACKET else 0.02
                    state["split"] = min(0.7, max(0.2, state["split"] + d))
                    state["grey"] = None
                events.appendleft(time.strftime("%H:%M:%S ") + "line split %.2f" % state["split"])
            if ev.type == pygame.KEYDOWN and ev.key == pygame.K_s:          # v4: save image + raw
                with lock:
                    raw, grey = state["raw"], state["grey"]
                if raw and grey:
                    stamp = time.strftime("cam_%Y%m%d_%H%M%S")
                    with open(stamp + ".bin", "wb") as fb:
                        fb.write(raw)
                    pygame.image.save(pygame.image.frombuffer(bytes(v for g in grey for v in (g, g, g)),
                                                              (HI_W, HI_H), "RGB"), stamp + ".png")
                    events.appendleft(time.strftime("%H:%M:%S ") + "saved %s.png / .bin" % stamp)
                else:
                    events.appendleft(time.strftime("%H:%M:%S ") + "no raw camera frame yet")
            if ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 1 and s:
                mx, my = ev.pos
                if ox <= mx < ox + GRID_W * scale and oy <= my < oy + GRID_H * scale:
                    xcm = (mx - ox) / (GRID_W * scale) * BOX_X_CM
                    ycm = (oy + GRID_H * scale - my) / (GRID_H * scale) * BOX_Y_CM     # y up
                    if V5_DIRECT:                                                    # v5: rotated map
                        xcm = (my - oy) / (GRID_H * scale) * BOX_X_CM
                        ycm = (mx - ox) / (GRID_W * scale) * BOX_Y_CM
                    zt.truth = int(xcm // (BOX_X_CM / s["cols"])) + s["cols"] * int(ycm // (BOX_Y_CM / s["rows"])) + 1
        with lock:
            s, img, fps, evs = state["status"], state["image"], state["fps"], list(events)
            raw, grey, method, split = state["raw"], state["grey"], state["method"], state["split"]
            raw_fresh = raw is not None and time.time() - state["raw_t"] < HI_SHOW_S
        if raw_fresh and grey is None and V5_DIRECT:                        # v5: Y image as sent
            wide = bytearray(HI_W * HI_H)
            wide[0::2] = raw
            wide[1::2] = raw
            grey = bytes(wide)
            state["line_bytes"] = 640
            with lock:
                if state["raw"] is raw:
                    state["grey"] = grey
        if raw_fresh and grey is None:                                      # v4: build the grey image
            # v4.1: line length measured on the frame (median of the last 5), the board's 'line'
            # value was 0.0 on 2026-12-14; it is only the fallback now
            line_hist.append(estimate_line(raw))
            line_bytes = sorted(line_hist)[len(line_hist) // 2]
            if not line_bytes and s:
                line_bytes = s["line"] * 8
            state["line_bytes"] = line_bytes
            grey = build_grey(raw, line_bytes, HI_METHODS[method], split)
            with lock:
                if state["raw"] is raw:
                    state["grey"] = grey
        if s:
            zt.update(s)
        screen.fill((24, 26, 32))
        # camera (as the sensor delivers it; floor overlays below use the zone coordinates)
        surf = pygame.Surface((GRID_W, GRID_H))
        if img:
            for y in range(GRID_H):
                for x in range(GRID_W):
                    v = img[y * GRID_W + x]
                    surf.set_at((x, y), (v, v, v) if v < 254 else (255, 40, 200) if v == 254 else (255, 40, 40))
        if raw_fresh and grey:                                              # v4: 320x240 grey image
            hi = pygame.image.frombuffer(bytes(v for g in grey for v in (g, g, g)), (HI_W, HI_H), "RGB")
            screen.blit(pygame.transform.smoothscale(hi, (GRID_W * scale, GRID_H * scale)), (ox, oy))
            dt = state["raw_dt"]
            text("320x240  %.1f fps  line %.0f B  split %.2f   [ ] S H J K U Q X E" % (
                1.0 / dt if dt > 0 else 0.0, state.get("line_bytes", 0), split), ox, oy - 22, (150, 200, 150))
        else:
            screen.blit(pygame.transform.scale(surf, (GRID_W * scale, GRID_H * scale)), (ox, oy))
        pygame.draw.rect(screen, (90, 90, 100), (ox - 1, oy - 1, GRID_W * scale + 2, GRID_H * scale + 2), 1)
        text("v5 map: M1 top-left, M2 top-right (box Y across)  click = true zone  Z  L calib  G exposure" if V5_DIRECT else
             "zones: origin bottom-left (ZONE6)  click = true zone  Z layout  L calib  C clear",
             ox, oy + GRID_H * scale + 6, (150, 150, 160))
        if s and V5_DIRECT:
            # v5: real box orientation (student 2026-12-15): long side Y (60 cm) horizontal, M1 top-left,
            # M2 top-right, M3 bottom middle -> screen x = Y (M1 -> M2), screen y = X (M1/M2 edge -> M3).
            # Zone numbers stay the firmware's (ZONE6: column along X, row along Y).
            kx, ky = GRID_W * scale / BOX_Y_CM, GRID_H * scale / BOX_X_CM   # px per cm (Y across, X down)
            sx = lambda xc, yc: ox + yc * kx
            sy = lambda xc, yc: oy + xc * ky
            cols, rows = s["cols"], s["rows"]
            zw, zh = BOX_X_CM / cols, BOX_Y_CM / rows
            live = s["zone_age"] < ZONE_SHOW_MS and s["zone_reason"] == 0 and s["zone"]
            for z in range(cols * rows):
                x0c, y0c = (z % cols) * zw, (z // cols) * zh
                rect = pygame.Rect(sx(x0c, y0c), sy(x0c, y0c), zh * kx, zw * ky)
                if live and z + 1 == s["zone"]:
                    hl = pygame.Surface(rect.size, pygame.SRCALPHA)
                    hl.fill((255, 60, 60, 90) if s["zone_cough"] else (255, 220, 0, 80))
                    screen.blit(hl, rect.topleft)
                if zt.truth == z + 1:
                    pygame.draw.rect(screen, (80, 255, 120), rect.inflate(-6, -6), 3)
                pygame.draw.rect(screen, (110, 110, 140), rect, 1)
                text(str(z + 1), rect.x + 4, rect.y + 2, (180, 180, 220))
            for name, (mx, my) in MICS.items():                            # microphones
                pygame.draw.circle(screen, (120, 255, 120), (int(sx(mx, my)), int(sy(mx, my))), 7, 2)
                text(name, sx(mx, my) + 9, sy(mx, my) - 8, (120, 255, 120))
            if live:                                                         # best point of the zone
                bx, by = sx(s["zone_x"], s["zone_y"]), sy(s["zone_x"], s["zone_y"])
                c = (255, 50, 50) if s["zone_cough"] else (255, 220, 0)
                pygame.draw.line(screen, c, (bx - 12, by), (bx + 12, by), 3)
                pygame.draw.line(screen, c, (bx, by - 12), (bx, by + 12), 3)
        if s and not V5_DIRECT:
            kx, ky = GRID_W * scale / BOX_X_CM, GRID_H * scale / BOX_Y_CM   # px per cm
            fx = lambda xc: ox + xc * kx                                     # floor -> screen, y up
            fy = lambda yc: oy + GRID_H * scale - yc * ky
            cols, rows = s["cols"], s["rows"]
            zw, zh = BOX_X_CM / cols, BOX_Y_CM / rows
            live = s["zone_age"] < ZONE_SHOW_MS and s["zone_reason"] == 0 and s["zone"]
            for z in range(cols * rows):
                x0c, y0c = (z % cols) * zw, (z // cols) * zh
                rect = pygame.Rect(fx(x0c), fy(y0c + zh), zw * kx, zh * ky)
                if live and z + 1 == s["zone"]:
                    hl = pygame.Surface(rect.size, pygame.SRCALPHA)
                    hl.fill((255, 60, 60, 90) if s["zone_cough"] else (255, 220, 0, 80))
                    screen.blit(hl, rect.topleft)
                if zt.truth == z + 1:
                    pygame.draw.rect(screen, (80, 255, 120), rect.inflate(-6, -6), 3)
                pygame.draw.rect(screen, (110, 110, 140), rect, 1)
                text(str(z + 1), rect.x + 4, rect.y + 2, (180, 180, 220))
            for name, (mx, my) in MICS.items():                            # microphones
                pygame.draw.circle(screen, (120, 255, 120), (int(fx(mx)), int(fy(my))), 7, 2)
                text(name, fx(mx) + 9, fy(my) - 8, (120, 255, 120))
            if live:                                                         # best point of the zone
                bx, by = fx(s["zone_x"]), fy(s["zone_y"])
                c = (255, 50, 50) if s["zone_cough"] else (255, 220, 0)
                pygame.draw.line(screen, c, (bx - 12, by), (bx + 12, by), 3)
                pygame.draw.line(screen, c, (bx, by - 12), (bx, by + 12), 3)
            for pid, immobile, x, y in s["pigs"]:                           # camera pigs (image coords)
                c = (255, 140, 0) if immobile else (60, 220, 255)
                pygame.draw.rect(screen, c, (ox + x * kx - 22, oy + y * ky - 22, 44, 44), 2)
                text("%d%s" % (pid, " still" if immobile else ""), ox + x * kx - 22, oy + y * ky - 42, c)
        # alarm banner
        if s:
            on = [n for i, n in enumerate(ALERT_NAMES) if s["alerts"] >> i & 1]
            level = FAIL if s["alerts"] & 1 or s["power_lost"] else WARN if on else OK
            text("ALARM: " + (" | ".join(on) if on else "none") + ("   (ack)" if s["ack"] else ""), ox, 18, colors[level], big)
            text("up %d s" % (s["uptime"] // 1000), 520, 22, (150, 150, 160))
        else:
            text("waiting for status frames from the Zybo ...", ox, 18, colors[WARN], big)
        # board status
        x0, y = 600, 18
        if view["sign"]:
            signboard.draw(screen, s, fps, memo, pygame.Rect(600, 14, 390, 756))
        elif s:
            section = None
            for sec, item, level, msg in judge(s, fps):
                if sec != section:
                    section = sec
                    y += 6
                    text(sec, x0, y, (200, 200, 255), big)
                    y += 26
                pygame.draw.rect(screen, colors[level], (x0, y + 3, 46, 16))
                text(level, x0 + 4, y + 2, (20, 20, 20))
                text("%-10s %s" % (item, msg), x0 + 56, y + 2)
                y += 21
        # tasks
        x1, y1 = 1000, 18
        text("Zybo tasks", x1, y1, (200, 200, 255), big)
        y1 += 30
        text("name      prio  cpu%  stack state", x1, y1, (150, 150, 160))
        y1 += 20
        if s:
            for t in sorted(s["tasks"], key=lambda t: -t["base"]):
                boosted = t["cur"] > t["base"]
                low = t["stack"] < STACK_MIN_WORDS
                color = colors[WARN] if boosted or low else (220, 220, 220)
                prio = "%d" % t["base"] if not boosted else "%d->%d" % (t["base"], t["cur"])
                state_name = TASK_STATES[t["state"]] if t["state"] < len(TASK_STATES) else "?"
                text("%-9s %-5s %5.1f %5d %s" % (t["name"], prio, t["cpu"], t["stack"], state_name), x1, y1, color)
                y1 += 19
            text("a->b: mutex priority inheritance", x1, y1 + 6, (150, 150, 160))
        # zone test table
        if view["sign"]:                           # 2026-12-15: cough record replaces the zone test table
            signboard.draw_coughs(screen, s, memo, pygame.Rect(1000, 548, 350, 226))
        else:
            zt.draw(text, 1000, 520, colors)
        # events
        ye = oy + GRID_H * scale + 36
        if view["sign"]:                       # 2026-12-15: virtual Uno LCD here, 3 log lines on the right
            signboard.draw_lcd(screen, s, pygame.Rect(ox, ye, GRID_W * scale, 780 - ye - 6))
            signboard.draw_events(screen, evs, pygame.Rect(1000, 372, 350, 168))
        else:
            text("events", ox, ye, (200, 200, 255), big)
            for i, e in enumerate(evs[:12]):
                text(e[:62], ox, ye + 28 + i * 19, (230, 230, 230) if i == 0 else (170, 170, 170))
        pygame.display.flip()
        clock.tick(10)


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--selftest":
        selftest()
    elif len(sys.argv) > 1:
        run(sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 115200)
    else:
        sys.exit(__doc__)
